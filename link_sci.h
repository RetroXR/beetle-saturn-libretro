#ifndef LINK_SCI_H__
#define LINK_SCI_H__

#include <stdbool.h>
#include <libretro.h>

/* The Saturn Link Cable on the frontend's link bus (link interface v1,
 * RETRO_ENVIRONMENT_GET_LINK_INTERFACE). See link_sci.c. */

/* The handshake, in retro_load_game once the region is known. False: the
 * frontend hosts no bus, and the socket stays empty. */
bool link_sci_init(retro_environment_t env);
/* Attach or detach the port. Only in retro_load_game, retro_reset,
 * retro_unserialize, retro_unload_game or at the top of retro_run. */
void link_sci_enable(bool on);
bool link_sci_attached(void);

/* Around the emulation of every retro_run while attached: the frame-start
 * advance, then the frame-end publish once the run loop has reached the
 * frame-end tick (SS_LinkStop). */
void link_sci_run_begin(void);
void link_sci_run_end(void);

/* retro_reset: the SH-2s let go of what they held armed for the peer. */
void link_sci_reset(void);

#endif
