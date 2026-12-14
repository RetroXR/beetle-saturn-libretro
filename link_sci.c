/* A Saturn Link Cable carried by the frontend's link bus.
 *
 * Two Saturns emulated in one process cannot reach each other on their own: a
 * frontend that runs several cores at once loads each from its own copy of the
 * shared library, so every global -- including a coordinator a core might host
 * -- exists once per console. The frontend is the only thing they share, so it
 * hosts the bus and the core joins it through RETRO_ENVIRONMENT_GET_LINK_INTERFACE
 * (link interface v1, libretro.h).
 *
 * The cable joins the two consoles' Communication Connectors, which carry the
 * serial port of each SH-2. What crosses here is bytes, per SH-2: the master's
 * TxD reaches the other console's master RxD and the slave's the slave's. A
 * byte is stamped with the moment it finishes arriving and lands when this
 * console's clock gets there, so when it lands depends on emulated time alone.
 *
 * Clocked mode has an extra half. The end driving SCK shifts the other end's
 * transmit register in while shifting its own out, so it needs to know what the
 * other end had LOADED at that instant. Each end therefore announces its loaded
 * byte (a HOLD) as it loads it, and the clocking end takes the latest one stamped
 * at or before the transfer. A message is receivable only once its landing tick
 * is below this port's grant, so before it samples the clocking end makes sure
 * its grant has passed the transfer's tick; the far end applies the same rule
 * when the clock arrives, and the two never disagree about a byte.
 *
 * Time. The port's clock is the master clock (SS_LinkClock), 1746818182 Hz
 * NTSC and 1734687500 Hz PAL. While the port is attached every retro_run runs
 * SS_LinkSpan() ticks of it, whatever the video frames do, and ends at the
 * first instruction boundary at or past the frame-end tick; the overshoot is
 * carried into the next run, whose frame-end tick is one span on. Inside a
 * run the scheduler stops both SH-2s at the grant (SS_EVENT_LINK), where this
 * driver lands what is due and advances again.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "link_sci.h"
#include "mednafen/ss/sci_link.h"

extern retro_log_printf_t log_cb;

/* Matches nothing but another Saturn's Communication Connector. */
#define SL_PROTOCOL RETRO_LINK_PROTOCOL_SATURN_SCI

/* A link cable has two ends. */
#define SL_MAX_PEERS 2

enum
{
   SL_BYTE = 1,   /* a byte off a TxD, stamped when it finishes arriving */
   SL_HOLD        /* clocked mode: what an external-clock end has loaded */
};

enum
{
   SL_FLAG_SYNC  = 1,
   SL_FLAG_ARMED = 2
};

/* Packed by hand:
 *   0 type  1 sender's bus index  2 cpu  3 value  4 flags  5 frame  6-7 zero
 *   8-11 bit time in master cycles, little-endian */
#define SL_MSG_SIZE 12

/* How far ahead the port promises, as fractions of a second of emulated time.
 *
 * A promise is a latency bound: once published it cannot be taken back, so
 * the first byte a game sends after a quiet spell is stamped no earlier than
 * the promise made DURING the quiet spell. At two thousand a second that was
 * half a millisecond, and Daytona USA's hello arrived four byte-times late and
 * was answered into a handshake that never finished. While either wired SH-2
 * has its port enabled the promise is one frame of the fastest port instead,
 * floored at BUSY_MAX so a port set to a rate no game uses cannot make the
 * consoles do nothing but meet. */
#define SL_IDLE_HZ     2000
#define SL_CABLED_HZ   20000
#define SL_BUSY_MAX_HZ 400000

#define SL_PENDING_MAX 512

/* Which SH-2s the cable actually wires, as a bit per CPU: the SLAVE only.
 *
 * The Communication Connector carries both SH-2s' serial lines, but crossing
 * the master's as well cannot be what the cable does. Every Saturn disc boots
 * through a Sega library routine that puts the MASTER SH-2's port in clocked
 * mode, sends a four-byte probe (80 11 3B 74) and listens for an answer; with
 * the master lines crossed, two cabled consoles answer each other's probe on
 * time and both boot into waiting for a development host that is not there.
 * Real consoles boot with the cable in, and every link game measured here
 * (Steeldom, GunGriffon II) talks on the slave SH-2's port, asynchronously. */
static unsigned sl_wired = 0x2u;
#define SL_WIRED sl_wired
#define SL_IS_WIRED(cpu) ((sl_wired >> ((cpu) & 1)) & 1u)

struct sl_event
{
   uint64_t tick;
   uint64_t seq;         /* arrival order, which settles a tie */
   uint8_t type;
   uint8_t cpu;
   uint8_t value;
   uint8_t flags;
   ss_sci_format fmt;
};

struct sl_hold
{
   bool armed;
   uint8_t value;
   uint64_t tick;
};

static struct retro_link_interface sl_link;
static bool sl_have_link;
static struct retro_link_port_info sl_info;
static const struct retro_link_port_info *sl_ports[2];

static retro_link_port_t *sl_handle;
static bool sl_attached;

static int sl_self_id;
static unsigned sl_peers;

static uint64_t sl_rate;
static uint64_t sl_span;

/* The port's ticks: where the current retro_run started (the last frame-end
 * tick), where it ends, the promise and the grant (RETRO_LINK_UNBOUNDED when
 * nothing bounds the port). */
static uint64_t sl_edge;
static uint64_t sl_end;
static uint64_t sl_safe;
static uint64_t sl_grant = RETRO_LINK_UNBOUNDED;
static bool sl_in_run;

static uint64_t sl_last_stamp[2];  /* per SH-2: a wire carries one byte at a time */
static uint32_t sl_last_span[2];

/* What the other console has armed, as far as this one may know by now. */
static struct sl_hold sl_peer_hold[2];
/* What this console armed, and the tick the other end can first see it. */
static struct sl_hold sl_my_hold[2];
/* A reset let go of an armed byte; the peer is told at the next run. */
static bool sl_unhold[2];

/* Received and not yet landed. */
static struct sl_event sl_pending[SL_PENDING_MAX];
static unsigned sl_pending_count;
static uint64_t sl_next_seq;

static void sl_log(enum retro_log_level level, const char *fmt, const char *arg)
{
   if (log_cb)
      log_cb(level, fmt, arg);
}

static uint64_t sl_stamp_floor(uint64_t tick)
{
   return tick < sl_safe ? sl_safe : tick;
}

static void sl_put32(uint8_t *p, uint32_t v)
{
   p[0] = (uint8_t)v;
   p[1] = (uint8_t)(v >> 8);
   p[2] = (uint8_t)(v >> 16);
   p[3] = (uint8_t)(v >> 24);
}

static uint32_t sl_get32(const uint8_t *p)
{
   return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* Sends only inside retro_run, where the CPUs run, and only to a peer. */
static void sl_send(uint64_t tick, uint8_t type, unsigned cpu, uint8_t value, uint8_t flags,
      const ss_sci_format *fmt)
{
   uint8_t msg[SL_MSG_SIZE];

   if (!sl_attached || !sl_in_run || sl_peers < 2)
      return;

   memset(msg, 0, sizeof(msg));
   msg[0] = type;
   msg[1] = (uint8_t)sl_self_id;
   msg[2] = (uint8_t)cpu;
   msg[3] = value;
   msg[4] = flags;
   if (fmt)
   {
      msg[5] = fmt->frame;
      sl_put32(msg + 8, fmt->bit_master);
   }
   sl_link.send_msg(sl_handle, sl_stamp_floor(tick), RETRO_LINK_BROADCAST, msg, sizeof(msg));
}

static void sl_forget_peer(void)
{
   sl_pending_count = 0;
   memset(sl_peer_hold, 0, sizeof(sl_peer_hold));
}

/* Tell a freshly cabled peer what this end is holding. A HOLD sent before the
 * cable existed went nowhere. */
static void sl_reannounce(void)
{
   unsigned cpu;

   for (cpu = 0; cpu < 2; cpu++)
   {
      if (!sl_my_hold[cpu].armed)
         continue;
      sl_my_hold[cpu].tick = sl_safe;
      sl_send(sl_safe, SL_HOLD, cpu, sl_my_hold[cpu].value, SL_FLAG_SYNC | SL_FLAG_ARMED, NULL);
   }
}

static void sl_refresh_peers(void)
{
   unsigned was = sl_peers;
   unsigned count = 0;
   int id = sl_link.peers(sl_handle, &count);

   if (id < 0 || count > SL_MAX_PEERS)
   {
      if (count > SL_MAX_PEERS && was <= SL_MAX_PEERS)
         sl_log(RETRO_LOG_WARN, "[link] %s: more than two consoles on one Saturn cable\n", SL_PROTOCOL);
      sl_self_id = 0;
      sl_peers = 0;
   }
   else
   {
      sl_self_id = id;
      sl_peers = count;
   }

   if (sl_peers == was)
      return;

   /* Whatever either end knew came from a bus that no longer exists. */
   sl_forget_peer();

   if (sl_peers >= 2)
   {
      sl_log(RETRO_LOG_INFO, "[link] %s: cable connected\n", SL_PROTOCOL);
      sl_reannounce();
   }
   else if (was >= 2)
      sl_log(RETRO_LOG_INFO, "[link] %s: cable disconnected\n", SL_PROTOCOL);
}

static void sl_queue(uint64_t tick, const uint8_t *msg)
{
   struct sl_event *ev = &sl_pending[sl_pending_count++];

   ev->tick = tick;
   ev->seq = sl_next_seq++;
   ev->type = msg[0];
   ev->cpu = msg[2] & 1;
   ev->value = msg[3];
   ev->flags = msg[4];
   ev->fmt.sync = (msg[4] & SL_FLAG_SYNC) != 0;
   ev->fmt.frame = msg[5];
   ev->fmt.bit_master = sl_get32(msg + 8);
}

/* Take what is receivable off the bus, as far as there is room. A message left
 * on the bus is still there at the next drain; one taken and dropped is gone,
 * and it is always the byte a game is waiting for. */
static void sl_drain(void)
{
   uint8_t msg[SL_MSG_SIZE];
   uint64_t tick;
   unsigned from;
   size_t len;

   if (!sl_attached)
      return;

   while (sl_pending_count < SL_PENDING_MAX)
   {
      len = sizeof(msg);
      if (!sl_link.recv_msg(sl_handle, &tick, &from, msg, &len))
      {
         if (!len)
            break;
         sl_link.recv_msg(sl_handle, NULL, NULL, NULL, NULL);   /* too long: not ours */
         continue;
      }
      if (len == SL_MSG_SIZE && (msg[0] == SL_BYTE || msg[0] == SL_HOLD))
         sl_queue(tick, msg);
   }
}

static void sl_apply(const struct sl_event *ev)
{
   switch (ev->type)
   {
      case SL_HOLD:
         sl_peer_hold[ev->cpu].armed = (ev->flags & SL_FLAG_ARMED) != 0;
         sl_peer_hold[ev->cpu].value = ev->value;
         sl_peer_hold[ev->cpu].tick = ev->tick;
         break;

      case SL_BYTE:
      {
         /* The peer clocked this end, if it drove SCK: did it see our HOLD? */
         const struct sl_hold *mine = &sl_my_hold[ev->cpu];
         bool seen = mine->armed && mine->tick <= ev->tick;

         if (ev->fmt.sync && seen)
            sl_my_hold[ev->cpu].armed = false;
         SS_SCI_Receive(ev->cpu, ev->value, &ev->fmt, seen);
         break;
      }
   }
}

/* Land everything received that is due by `now`, oldest first, ties in
 * arrival order. */
static void sl_release(uint64_t now)
{
   for (;;)
   {
      unsigned i, best = SL_PENDING_MAX;

      for (i = 0; i < sl_pending_count; i++)
      {
         if (sl_pending[i].tick > now)
            continue;
         if (best == SL_PENDING_MAX ||
             sl_pending[i].tick < sl_pending[best].tick ||
             (sl_pending[i].tick == sl_pending[best].tick && sl_pending[i].seq < sl_pending[best].seq))
            best = i;
      }
      if (best == SL_PENDING_MAX)
         return;

      {
         struct sl_event ev = sl_pending[best];
         sl_pending[best] = sl_pending[--sl_pending_count];
         sl_apply(&ev);
      }
   }
}

/* How far past where it stands the port promises: one frame of the fastest
 * enabled wired port, or the idle interval. */
static uint64_t sl_grain(void)
{
   uint64_t fastest = SS_SCI_FastestFrameMaster(SL_WIRED);
   bool busy = sl_peers >= 2 && fastest != 0;
   uint64_t ceiling = sl_rate / (sl_peers >= 2 ? SL_CABLED_HZ : SL_IDLE_HZ);
   uint64_t grain = busy ? fastest : ceiling;

   if (busy && grain < sl_rate / SL_BUSY_MAX_HZ)
      grain = sl_rate / SL_BUSY_MAX_HZ;
   if (grain > ceiling)
      grain = ceiling;
   if (grain < 1)
      grain = 1;
   return grain;
}

/* Publish `local` and a promise past it, ask for as much of the run as the
 * promise allows, and take what became receivable. `at_least` raises the
 * promise to reach a tick the caller needs granted. */
static void sl_advance(uint64_t local, uint64_t at_least)
{
   uint32_t wake = RETRO_LINK_WAKE_MESSAGE;
   uint64_t request, grant;

   if (sl_safe < local + sl_grain())
      sl_safe = local + sl_grain();
   if (sl_safe < at_least)
      sl_safe = at_least;
   request = sl_safe < sl_end ? sl_safe : sl_end;
   if (request < local)
      request = local;

   grant = sl_link.advance(sl_handle, local, sl_safe, request, &wake);
   /* A grant that does not move the port would stop it for good; the bus
    * never gives one to a request past where the port stands. */
   if (grant != RETRO_LINK_UNBOUNDED && grant <= local && request > local)
      grant = RETRO_LINK_UNBOUNDED;
   sl_grant = grant;

   if (wake & (RETRO_LINK_WAKE_TOPOLOGY | RETRO_LINK_WAKE_DETACHED))
      sl_refresh_peers();
   sl_drain();
}

/* ── the driver the SCI sees ──────────────────────────────────────────────── */

static void sl_drv_tx(unsigned cpu, uint8_t value, const ss_sci_format *fmt, int32_t ts)
{
   uint64_t land;
   /* A frame's length from SMR's shape bits: start, 7 or 8 data, parity, 1 or 2
    * stop. */
   uint32_t bits = fmt->sync ? 8u : 1u + ((fmt->frame & 0x40) ? 7u : 8u)
         + ((fmt->frame & 0x20) ? 1u : 0u) + ((fmt->frame & 0x08) ? 2u : 1u);
   uint32_t span = fmt->bit_master * bits;

   cpu &= 1;
   if (!sl_attached || !sl_in_run || sl_peers < 2 || !SL_IS_WIRED(cpu))
      return;

   land = sl_stamp_floor(SS_LinkClock(ts));
   /* Bytes leave a serial port a frame apart, and arrive that way, however far
    * the promise pushed the one before. */
   if (sl_last_span[cpu] && land < sl_last_stamp[cpu] + sl_last_span[cpu])
      land = sl_last_stamp[cpu] + sl_last_span[cpu];
   sl_last_stamp[cpu] = land;
   sl_last_span[cpu] = span;

   sl_send(land, SL_BYTE, cpu, value, fmt->sync ? SL_FLAG_SYNC : 0, fmt);
}

static bool sl_drv_sample(unsigned cpu, uint8_t *value, int32_t ts)
{
   uint64_t now = SS_LinkClock(ts);
   struct sl_hold *h;

   cpu &= 1;
   if (!sl_attached || !sl_in_run || sl_peers < 2 || !SL_IS_WIRED(cpu))
      return false;

   /* Every HOLD stamped up to the transfer must be receivable, which takes a
    * grant past it. Inside the span that is one more advance; at its very
    * end the transfer finishes in the instruction past the frame-end tick,
    * and what lands after the grant waits for the next run. */
   if (sl_grant != RETRO_LINK_UNBOUNDED && now >= sl_grant && now < sl_end)
      sl_advance(sl_grant, now + 1);
   sl_release(now);

   h = &sl_peer_hold[cpu];
   if (!h->armed || h->tick > now)
      return false;

   *value = h->value;
   h->armed = false;   /* clocked out; the peer arms the next one itself */
   return true;
}

static void sl_drv_hold(unsigned cpu, uint8_t value, bool armed, int32_t ts)
{
   uint64_t tick = sl_stamp_floor(SS_LinkClock(ts));

   cpu &= 1;
   if (!SL_IS_WIRED(cpu))
      return;
   sl_my_hold[cpu].armed = armed;
   sl_my_hold[cpu].value = value;
   sl_my_hold[cpu].tick = tick;
   sl_unhold[cpu] = false;

   sl_send(tick, SL_HOLD, cpu, value, SL_FLAG_SYNC | (armed ? SL_FLAG_ARMED : 0), NULL);
}

static void sl_drv_sync(int32_t ts)
{
   if (!sl_attached || !sl_in_run)
      return;
   sl_release(SS_LinkClock(ts));
}

/* SS_EVENT_LINK. */
static int32_t sl_drv_deadline(int32_t ts)
{
   uint64_t now, next;
   int32_t at;
   unsigned i;

   if (!sl_attached || !sl_in_run)
      return SS_SCI_NO_DEADLINE;

   now = SS_LinkClock(ts);
   for (;;)
   {
      sl_release(now);
      if (now >= sl_end)
      {
         SS_LinkStop();
         return SS_SCI_NO_DEADLINE;
      }
      if (sl_grant == RETRO_LINK_UNBOUNDED || now < sl_grant)
         break;
      /* The CPUs finished an instruction at or past the grant: on the port
       * they stopped at the grant, and the time past it is carried on. */
      sl_advance(sl_grant, 0);
   }

   next = sl_end;
   if (sl_grant != RETRO_LINK_UNBOUNDED && sl_grant < next)
      next = sl_grant;
   /* A byte lands at its own tick, not at the next meeting: two bytes handed
    * over on one cycle are an overrun. */
   for (i = 0; i < sl_pending_count; i++)
      if (sl_pending[i].tick > now && sl_pending[i].tick < next)
         next = sl_pending[i].tick;

   at = SS_LinkTimestamp(next);
   return at > ts ? at : ts + 1;
}

static const ss_sci_driver sl_driver = {
   sl_drv_tx,
   sl_drv_sample,
   sl_drv_hold,
   sl_drv_sync,
   sl_drv_deadline,
};

/* ── the handshake, attach and detach ─────────────────────────────────────── */

bool link_sci_init(retro_environment_t env)
{
   if (sl_have_link || !env)
      return sl_have_link;

   sl_rate = SS_LinkClockRate();
   sl_span = SS_LinkSpan();
   if (!sl_rate)
      return false;

   memset(&sl_info, 0, sizeof(sl_info));
   sl_info.port        = 0;
   sl_info.protocol_id = SL_PROTOCOL;
   sl_info.desc        = "Communication Connector";
   sl_info.clock_rate  = sl_rate;
   sl_info.max_ports   = SL_MAX_PEERS;
   sl_info.flags       = 0;
   sl_info.idle_ticks  = 0;
   sl_ports[0] = &sl_info;
   sl_ports[1] = NULL;

   memset(&sl_link, 0, sizeof(sl_link));
   sl_link.interface_version = RETRO_LINK_INTERFACE_VERSION;
   sl_link.ports = sl_ports;
   sl_link.flags = 0;
   if (!env(RETRO_ENVIRONMENT_GET_LINK_INTERFACE, &sl_link) || sl_link.interface_version < 1)
   {
      memset(&sl_link, 0, sizeof(sl_link));
      return false;
   }

   /* SS_LINK_WIRED=<mask> overrides which SH-2s the cable joins, for
    * finding out what a game uses; see SL_WIRED. */
   if (getenv("SS_LINK_WIRED"))
      sl_wired = (unsigned)atoi(getenv("SS_LINK_WIRED")) & 3u;

   sl_have_link = true;
   return true;
}

static void sl_attach(void)
{
   if (sl_attached || !sl_have_link)
      return;

   sl_handle = sl_link.attach(0, SL_PROTOCOL, sl_rate);
   if (!sl_handle)
   {
      sl_log(RETRO_LOG_WARN, "[link] %s: the frontend refused the port\n", SL_PROTOCOL);
      return;
   }

   sl_attached = true;
   sl_in_run = false;
   sl_self_id = 0;
   sl_peers = 0;
   /* The port stands where the console is: at a frame edge, so the video
    * frame is not open and its timestamp is 0. */
   sl_edge = SS_LinkClock(0);
   sl_end = sl_edge + sl_span;
   if (sl_safe < sl_edge)
      sl_safe = sl_edge;
   sl_grant = RETRO_LINK_UNBOUNDED;
   sl_pending_count = 0;
   memset(sl_last_stamp, 0, sizeof(sl_last_stamp));
   memset(sl_last_span, 0, sizeof(sl_last_span));
   memset(sl_peer_hold, 0, sizeof(sl_peer_hold));

   SS_SCI_SetDriver(&sl_driver);
   sl_log(RETRO_LOG_INFO, "[link] %s: Communication Connector attached\n", SL_PROTOCOL);
}

static void sl_detach(void)
{
   SS_SCI_SetDriver(NULL);

   if (sl_attached)
   {
      sl_link.detach(sl_handle);
      sl_attached = false;
   }
   sl_in_run = false;
   sl_pending_count = 0;
   sl_peers = 0;
   sl_grant = RETRO_LINK_UNBOUNDED;
}

void link_sci_enable(bool on)
{
   if (on)
      sl_attach();
   else
      sl_detach();
}

bool link_sci_attached(void)
{
   return sl_attached;
}

void link_sci_reset(void)
{
   unsigned cpu;

   /* The reset button: what was sent stays sent and what is on its way still
    * lands. Only a byte this console had armed for the peer to clock is gone,
    * and the peer hears so at the next run. */
   for (cpu = 0; cpu < 2; cpu++)
   {
      if (sl_my_hold[cpu].armed)
      {
         sl_my_hold[cpu].armed = false;
         sl_unhold[cpu] = true;
      }
   }
}

/* ── the run ──────────────────────────────────────────────────────────────── */

void link_sci_run_begin(void)
{
   unsigned cpu;

   if (!sl_attached)
      return;

   sl_in_run = true;
   sl_end = sl_edge + sl_span;

   /* The frame-start advance, before anything is emulated or any other call
    * is made on the port. */
   sl_advance(sl_edge, 0);
   sl_refresh_peers();

   for (cpu = 0; cpu < 2; cpu++)
   {
      if (!sl_unhold[cpu])
         continue;
      sl_unhold[cpu] = false;
      sl_my_hold[cpu].tick = sl_safe;
      sl_send(sl_safe, SL_HOLD, cpu, sl_my_hold[cpu].value, SL_FLAG_SYNC, NULL);
   }
}

void link_sci_run_end(void)
{
   uint32_t wake = RETRO_LINK_WAKE_MESSAGE;

   if (!sl_attached || !sl_in_run)
      return;

   /* The frame-end publish: the port stands at the frame-end tick, whatever
    * the last instruction ran past it, and asks for nothing. */
   if (sl_safe < sl_end)
      sl_safe = sl_end;
   sl_grant = sl_link.advance(sl_handle, sl_end, sl_safe, sl_end, &wake);
   if (wake & (RETRO_LINK_WAKE_TOPOLOGY | RETRO_LINK_WAKE_DETACHED))
      sl_refresh_peers();
   sl_drain();

   sl_edge = sl_end;
   sl_in_run = false;
}

/* ── the driver's state, in the savestate's LINK section ──────────────────── */

#define SL_STATE_MAGIC   0x4b4e4c53u /* "SLNK" */
#define SL_STATE_VERSION 2u

/* Packed by hand, little-endian, every byte written: padding left to chance
 * would make two identical states hash differently. */
struct sl_packer
{
   uint8_t *p;
   const uint8_t *q;
};

static void sl_w8(struct sl_packer *k, uint8_t v) { *k->p++ = v; }
static void sl_w32(struct sl_packer *k, uint32_t v) { sl_put32(k->p, v); k->p += 4; }
static void sl_w64(struct sl_packer *k, uint64_t v) { sl_w32(k, (uint32_t)v); sl_w32(k, (uint32_t)(v >> 32)); }
static uint8_t sl_r8(struct sl_packer *k) { return *k->q++; }
static uint32_t sl_r32(struct sl_packer *k) { uint32_t v = sl_get32(k->q); k->q += 4; return v; }
static uint64_t sl_r64(struct sl_packer *k) { uint64_t lo = sl_r32(k); return lo | ((uint64_t)sl_r32(k) << 32); }

/* The fixed part is 117 bytes and each queued event 26. */
typedef char sl_state_fits[(117 + SL_PENDING_MAX * 26 <= SS_LINK_STATE_BYTES) ? 1 : -1];

static void sl_w_hold(struct sl_packer *k, const struct sl_hold *h)
{
   sl_w8(k, h->armed ? 1 : 0);
   sl_w8(k, h->value);
   sl_w64(k, h->tick);
}

static void sl_r_hold(struct sl_packer *k, struct sl_hold *h)
{
   h->armed = sl_r8(k) != 0;
   h->value = sl_r8(k);
   h->tick = sl_r64(k);
}

void SS_LinkDriverStateSave(uint8_t *blob)
{
   struct sl_packer k;
   unsigned i;

   k.p = blob;
   sl_w32(&k, SL_STATE_MAGIC);
   sl_w32(&k, SL_STATE_VERSION);
   sl_w32(&k, (uint32_t)sl_self_id);
   sl_w32(&k, sl_peers);
   sl_w64(&k, sl_edge);
   sl_w64(&k, sl_safe);
   sl_w64(&k, sl_grant);
   for (i = 0; i < 2; i++)
   {
      sl_w64(&k, sl_last_stamp[i]);
      sl_w32(&k, sl_last_span[i]);
   }
   for (i = 0; i < 2; i++)
      sl_w_hold(&k, &sl_peer_hold[i]);
   for (i = 0; i < 2; i++)
      sl_w_hold(&k, &sl_my_hold[i]);
   sl_w8(&k, (uint8_t)((sl_unhold[0] ? 1 : 0) | (sl_unhold[1] ? 2 : 0)));
   sl_w32(&k, sl_pending_count);
   sl_w64(&k, sl_next_seq);
   for (i = 0; i < sl_pending_count; i++)
   {
      const struct sl_event *ev = &sl_pending[i];
      sl_w64(&k, ev->tick);
      sl_w64(&k, ev->seq);
      sl_w8(&k, ev->type);
      sl_w8(&k, ev->cpu);
      sl_w8(&k, ev->value);
      sl_w8(&k, ev->flags);
      sl_w8(&k, ev->fmt.sync ? 1 : 0);
      sl_w8(&k, ev->fmt.frame);
      sl_w32(&k, ev->fmt.bit_master);
   }
}

bool SS_LinkDriverStateLoad(const uint8_t *blob)
{
   struct sl_packer k;
   unsigned i, count;
   uint8_t unhold;

   k.q = blob;
   if (sl_r32(&k) != SL_STATE_MAGIC || sl_r32(&k) != SL_STATE_VERSION)
      return false;
   sl_self_id = (int)sl_r32(&k);
   sl_peers = sl_r32(&k);
   sl_edge = sl_r64(&k);
   sl_safe = sl_r64(&k);
   sl_grant = sl_r64(&k);
   for (i = 0; i < 2; i++)
   {
      sl_last_stamp[i] = sl_r64(&k);
      sl_last_span[i] = sl_r32(&k);
   }
   for (i = 0; i < 2; i++)
      sl_r_hold(&k, &sl_peer_hold[i]);
   for (i = 0; i < 2; i++)
      sl_r_hold(&k, &sl_my_hold[i]);
   unhold = sl_r8(&k);
   sl_unhold[0] = (unhold & 1) != 0;
   sl_unhold[1] = (unhold & 2) != 0;
   count = sl_r32(&k);
   if (count > SL_PENDING_MAX)
      count = SL_PENDING_MAX;
   sl_next_seq = sl_r64(&k);
   for (i = 0; i < count; i++)
   {
      struct sl_event *ev = &sl_pending[i];
      ev->tick = sl_r64(&k);
      ev->seq = sl_r64(&k);
      ev->type = sl_r8(&k);
      ev->cpu = sl_r8(&k);
      ev->value = sl_r8(&k);
      ev->flags = sl_r8(&k);
      ev->fmt.sync = sl_r8(&k) != 0;
      ev->fmt.frame = sl_r8(&k);
      ev->fmt.bit_master = sl_r32(&k);
   }
   sl_pending_count = count;
   sl_end = sl_edge + sl_span;
   sl_in_run = false;
   return true;
}
