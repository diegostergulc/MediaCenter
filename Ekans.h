#ifndef EKANS_H
#define EKANS_H

/*
 * Standalone: call GLCD_Init() once, then Ekans_Run().
 * Integration: call Ekans_Run() from the menu. It returns on EXIT.
 * Timer1 is dedicated to the game's millisecond clock.
 * Game Over screen shows cause of collision, food, length, best score.
 * CENTER restarts; LEFT exits back to the caller's menu.
 */
void Ekans_Run(void);

#endif
