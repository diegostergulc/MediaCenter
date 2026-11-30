#ifndef MEDIA_CENTER_GALLERY_H
#define MEDIA_CENTER_GALLERY_H

#include <stdint.h>

/* Uses the menu's existing joystick reader, preserving its debounce logic.
 * LEFT and RIGHT select photographs; CENTER exits to the caller.
 */
void Gallery_Run(uint32_t (*read_joystick)(void));

#endif
