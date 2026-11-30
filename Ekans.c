/*
 * EKANS - reverse Snake for NXP LPC1768 / MCB1700
 * Starting length: 180 cells on a 220-cell Hamiltonian cycle. Each food shrinks by one and swaps HEAD/TAIL.
 * Win when length reaches 1. Wall / self collision ends the round.
 * Controls: D-pad steer; CENTER pause; pause: CENTER resume,
 *           UP restart, LEFT exit; end screen: CENTER restart, LEFT exit.
 *
 * No USB/audio/photo dependencies. GLCD_Init() must be called by caller.
 * Timer1 is polled as a free-running 1 ms counter; no Timer1 ISR is needed.
 */
#include "LPC17xx.h"
#include "GLCD.h"
#include "Ekans.h"
#include <stdint.h>
#include <stdio.h>

/* The supplied system_LPC17xx.c provides this clock variable. */
extern uint32_t SystemCoreClock;

#define EK_COLS          20U
#define EK_ROWS          11U
#define EK_CELL          16U
#define EK_BOARD_Y       32U
#define EK_START_LENGTH  180U
#define EK_START_MS      380U
#define EK_MIN_MS        185U
#define EK_SPEED_STEP    1U
#define EK_DEBOUNCE_MS   25U

#define EK_JOY_CENTER (1UL << 20)
#define EK_JOY_UP     (1UL << 23)
#define EK_JOY_RIGHT  (1UL << 24)
#define EK_JOY_DOWN   (1UL << 25)
#define EK_JOY_LEFT   (1UL << 26)
#define EK_JOY_ALL    (EK_JOY_CENTER|EK_JOY_UP|EK_JOY_RIGHT|EK_JOY_DOWN|EK_JOY_LEFT)

typedef struct { uint8_t x; uint8_t y; } EkCell;
typedef enum { EK_RIGHT=0, EK_DOWN=1, EK_LEFT=2, EK_UP=3 } EkDirection;
typedef enum { EK_TITLE=0, EK_PLAYING=1, EK_PAUSED=2, EK_LOST=3, EK_WON=4 } EkMode;
typedef enum { EK_HIT_NONE=0, EK_HIT_WALL=1, EK_HIT_BODY=2 } EkCollision;

static EkCell body[EK_START_LENGTH];
static EkCell reversal_body[EK_START_LENGTH];
static EkCell cycle[EK_COLS * EK_ROWS];
/* Flood-fill workspace is static: startup stack in this Keil example is 512 B. */
static uint8_t food_visited[EK_COLS * EK_ROWS];
static uint16_t food_queue[EK_COLS * EK_ROWS];
static uint16_t food_candidates[EK_COLS * EK_ROWS];
static EkCell food;
static uint8_t length;
static uint8_t score;
static uint8_t best_score;
static EkDirection direction;
static EkDirection last_movement_direction;
static EkMode mode;
static EkCollision last_collision;
static uint32_t rng_state = 0x41C6CE57UL;
static uint32_t last_step_ms;
static uint32_t move_interval_ms;

/* For Keil Watch; these are updated by the foreground game. */
volatile uint32_t ekans_debug_length;
volatile uint32_t ekans_debug_score;
volatile uint32_t ekans_debug_mode;

static uint32_t ek_millis(void)
{
    return LPC_TIM1->TC;
}

static void ek_timer_start(void)
{
    uint32_t divisor;
    uint32_t clock_hz;
    uint32_t peripheral_clock;

    SystemCoreClockUpdate();
    clock_hz = SystemCoreClock;

    /* Timer1 PCLKSEL0 fields are bits 5:4. */
    switch ((LPC_SC->PCLKSEL0 >> 4) & 3UL) {
        case 1UL: divisor = 1UL; break;
        case 2UL: divisor = 2UL; break;
        case 3UL: divisor = 8UL; break;
        default:  divisor = 4UL; break;
    }
    peripheral_clock = clock_hz / divisor;

    LPC_SC->PCONP |= (1UL << 2);       /* Power Timer1 */
    LPC_TIM1->TCR = 0x02UL;           /* Reset TC and prescaler */
    LPC_TIM1->CTCR = 0UL;            /* Timer mode */
    LPC_TIM1->PR = (peripheral_clock / 1000UL) - 1UL;
    LPC_TIM1->MCR = 0UL;             /* Free-running, no match interrupts */
    LPC_TIM1->TCR = 0x01UL;          /* Start */
}

static void ek_timer_stop(void)
{
    LPC_TIM1->TCR = 0UL;
}

static void ek_joystick_init(void)
{
    LPC_PINCON->PINSEL3 &= ~((3UL << 8) | (3UL << 14) |
                             (3UL << 16) | (3UL << 18) | (3UL << 20));
    LPC_PINCON->PINMODE3 &= ~((3UL << 8) | (3UL << 14) |
                              (3UL << 16) | (3UL << 18) | (3UL << 20));
    LPC_GPIO1->FIODIR &= ~EK_JOY_ALL;
}

/* Non-blocking, single event per press, debounced at 25 ms. */
static uint32_t ek_key_event(void)
{
    static uint32_t last_raw = 0UL;
    static uint32_t stable = 0UL;
    static uint32_t changed_at = 0UL;
    uint32_t raw = (~LPC_GPIO1->FIOPIN) & EK_JOY_ALL;
    uint32_t now = ek_millis();

    if (raw != last_raw) {
        last_raw = raw;
        changed_at = now;
    }
    if (raw != stable && (uint32_t)(now - changed_at) >= EK_DEBOUNCE_MS) {
        stable = raw;
        if (stable != 0UL) return stable;
    }
    return 0UL;
}

static uint32_t ek_random(void)
{
    rng_state = rng_state * 1664525UL + 1013904223UL;
    return rng_state;
}

static int ek_same(EkCell a, EkCell b)
{
    return (a.x == b.x && a.y == b.y);
}

static int ek_on_snake(EkCell cell)
{
    uint32_t i;
    for (i = 0UL; i < length; i++) {
        if (ek_same(cell, body[i])) return 1;
    }
    return 0;
}

static void ek_draw_cell(EkCell cell, uint16_t color)
{
    /* A 14 x 14 block with a 2-pixel black separation. */
    GLCD_SetTextColor(color);
    GLCD_SetBackColor(Black);
    GLCD_Bargraph((unsigned int)cell.x * EK_CELL + 1U,
                  EK_BOARD_Y + (unsigned int)cell.y * EK_CELL + 1U,
                  EK_CELL - 2U, EK_CELL - 2U, 1024U);
}

static void ek_draw_hud(void)
{
    char line[54];
    GLCD_SetBackColor(Black);
    GLCD_SetTextColor(White);
    sprintf(line, "EKANS  FOOD:%03u  LENGTH:%03u  BEST:%03u  ",
            (unsigned int)score, (unsigned int)length,
            (unsigned int)best_score);
    GLCD_DisplayString(0U, 0U, 0U, (unsigned char *)line);
    GLCD_SetTextColor(Cyan);
    GLCD_DisplayString(2U, 0U, 0U,
                       (unsigned char *)"Eat to SHRINK and swap HEAD/TAIL!");
    GLCD_DisplayString(27U, 0U, 0U,
                       (unsigned char *)"D-PAD: STEER   CENTER: PAUSE       ");
    GLCD_SetTextColor(White);
    GLCD_DisplayString(29U, 0U, 0U,
                       (unsigned char *)"Avoid walls and your own body.     ");
}

static void ek_draw_board(void)
{
    uint32_t i;
    GLCD_Clear(Black);
    GLCD_SetTextColor(DarkGrey);
    GLCD_SetBackColor(Black);
    GLCD_Bargraph(0U, EK_BOARD_Y - 1U, 320U, 1U, 1024U);
    GLCD_Bargraph(0U, EK_BOARD_Y + EK_ROWS * EK_CELL, 320U, 1U, 1024U);
    ek_draw_hud();
    for (i = length; i > 1UL; i--) ek_draw_cell(body[i - 1UL], Green);
    ek_draw_cell(body[0], Yellow);
    ek_draw_cell(food, Red);
}


static void ek_write_screen(const char *line0,
                            const char *line1,
                            const char *line2,
                            const char *line3)
{
    GLCD_Clear(Black);
    GLCD_SetBackColor(Black);

    /* Large centered title */
    GLCD_SetTextColor(Cyan);
    GLCD_DisplayString(
        1U, 7U, 1U,
        (unsigned char *)"EKANS"
    );

    /* Instructions below the title */
    GLCD_SetTextColor(White);

    GLCD_DisplayString(
        8U, 0U, 0U,
        (unsigned char *)line0
    );

    GLCD_DisplayString(
        12U, 0U, 0U,
        (unsigned char *)line1
    );

    GLCD_DisplayString(
        16U, 0U, 0U,
        (unsigned char *)line2
    );

    GLCD_DisplayString(
        20U, 0U, 0U,
        (unsigned char *)line3
    );
}

/* Separate Game Over screen: shown once upon entering EK_LOST.
   Font 1 is 16 pixels high; font 0 is 8 pixels high on this GLCD driver. */
static void ek_draw_game_over(void)
{
    char line[40];

    /* Clear the previous screen */
    GLCD_Clear(Black);
    GLCD_SetBackColor(Black);

    /* Main title - large font */
    GLCD_SetTextColor(Red);
    GLCD_DisplayString(
        1U, 5U, 1U,
        (unsigned char *)"GAME OVER"
    );

    /* Collision information - small font */
    GLCD_SetTextColor(Yellow);

    if (last_collision == EK_HIT_WALL) {
        GLCD_DisplayString(
            8U, 0U, 0U,
            (unsigned char *)"Collision: WALL"
        );
    }
    else if (last_collision == EK_HIT_BODY) {
        GLCD_DisplayString(
            8U, 0U, 0U,
            (unsigned char *)"Collision: SNAKE BODY"
        );
    }

    /* Game statistics */
    GLCD_SetTextColor(White);

    sprintf(line, "FOOD COLLECTED: %u",
            (unsigned int)score);
    GLCD_DisplayString(
        12U, 0U, 0U, (unsigned char *)line
    );

    sprintf(line, "REMAINING LENGTH: %u",
            (unsigned int)length);
    GLCD_DisplayString(
        15U, 0U, 0U, (unsigned char *)line
    );

    sprintf(line, "BEST SCORE: %u",
            (unsigned int)best_score);
    GLCD_DisplayString(
        18U, 0U, 0U, (unsigned char *)line
    );

    /* Controls */
    GLCD_SetTextColor(Cyan);

    GLCD_DisplayString(
        23U, 0U, 0U,
        (unsigned char *)"CENTER: RESTART"
    );

    GLCD_DisplayString(
        26U, 0U, 0U,
        (unsigned char *)"LEFT: MAIN MENU"
    );
}


/* Build a single continuous 220-cell cycle. Each consecutive pair of
   positions (including the last to the first) is orthogonally adjacent.
   The top row forms the return path. Even width makes the cycle possible. */
static void ek_build_cycle(void)
{
    uint32_t i = 0UL;
    uint32_t x, y;
    for (y = 0UL; y < EK_ROWS; y++) {
        cycle[i].x = 0U;
        cycle[i++].y = (uint8_t)y;
    }
    for (x = 1UL; x < EK_COLS; x++) {
        if (x & 1UL) {
            for (y = EK_ROWS; y-- > 1UL;) {
                cycle[i].x = (uint8_t)x;
                cycle[i++].y = (uint8_t)y;
            }
        } else {
            for (y = 1UL; y < EK_ROWS; y++) {
                cycle[i].x = (uint8_t)x;
                cycle[i++].y = (uint8_t)y;
            }
        }
    }
    for (x = EK_COLS; x-- > 1UL;) {
        cycle[i].x = (uint8_t)x;
        cycle[i++].y = 0U;
    }
}

/* A short flood fill picks food from empty cells reachable from the head.
   This avoids spawning unreachable food inside enclosed empty pockets.
   Because the snake moves, this is a snapshot, not a guarantee that a
   particular player trajectory will remain safe. */
static void ek_new_food(void)
{
    uint16_t front = 0U, rear = 0U, count = 0U;
    uint32_t i, dir;
    int16_t nx, ny;
    uint16_t pos, nxt;
    EkCell cell;
    static const int8_t dx[4] = {1, 0, -1, 0};
    static const int8_t dy[4] = {0, 1, 0, -1};

    for (i = 0UL; i < EK_COLS * EK_ROWS; i++) food_visited[i] = 0U;
    pos = (uint16_t)((uint32_t)body[0].y * EK_COLS + body[0].x);
    food_visited[pos] = 1U;
    food_queue[rear++] = pos;

    while (front < rear) {
        pos = food_queue[front++];
        for (dir = 0UL; dir < 4UL; dir++) {
            nx = (int16_t)(pos % EK_COLS) + dx[dir];
            ny = (int16_t)(pos / EK_COLS) + dy[dir];
            if (nx < 0 || nx >= (int16_t)EK_COLS ||
                ny < 0 || ny >= (int16_t)EK_ROWS) continue;
            nxt = (uint16_t)((uint32_t)ny * EK_COLS + (uint32_t)nx);
            if (food_visited[nxt]) continue;
            food_visited[nxt] = 1U;
            cell.x = (uint8_t)nx;
            cell.y = (uint8_t)ny;
            if (ek_on_snake(cell)) continue;
            food_queue[rear++] = nxt;
            food_candidates[count++] = nxt;
        }
    }

    if (count != 0U) {
        pos = food_candidates[ek_random() % count];
        food.x = (uint8_t)(pos % EK_COLS);
        food.y = (uint8_t)(pos / EK_COLS);
        return;
    }

    /* Defensive fallback: choose any unoccupied tile if no empty tile
       is connected to the head. This only happens after being trapped. */
    pos = (uint16_t)(ek_random() % (EK_COLS * EK_ROWS));
    for (i = 0UL; i < EK_COLS * EK_ROWS; i++) {
        uint16_t check = (uint16_t)((pos + i) % (EK_COLS * EK_ROWS));
        cell.x = (uint8_t)(check % EK_COLS);
        cell.y = (uint8_t)(check / EK_COLS);
        if (!ek_on_snake(cell)) {
            food = cell;
            return;
        }
    }
}

static void ek_new_game(void)
{
    uint32_t i;
    EkCell head, next;
    uint32_t cycle_tail = 25UL; /* On a straight run; outward reverse is legal. */
    uint32_t cycle_head = cycle_tail + EK_START_LENGTH - 1U;
    length = EK_START_LENGTH;
    score = 0U;
    last_collision = EK_HIT_NONE;

    /* 180 consecutive positions of a closed 220-cell route, leaving
       a connected 40-cell corridor between both snake endpoints.
       The old tail can therefore safely become the new head at the
       first food pickup, instead of immediately hitting a wall. */
    ek_build_cycle();
    for (i = 0UL; i < EK_START_LENGTH; i++) {
        body[i] = cycle[cycle_head - i];
    }
    head = body[0];
    next = cycle[cycle_head + 1UL];
    if (next.x > head.x) direction = EK_RIGHT;
    else if (next.x < head.x) direction = EK_LEFT;
    else if (next.y > head.y) direction = EK_DOWN;
    else direction = EK_UP;
    last_movement_direction = direction;
    move_interval_ms = EK_START_MS;
    rng_state ^= ek_millis() + 0x9E3779B9UL;
    /* First food is one legal forward step from the head. */
    food = next;
    ekans_debug_length = length;
    ekans_debug_score = score;
    mode = EK_PLAYING;
    last_step_ms = ek_millis();
    ek_draw_board();
}

static EkDirection ek_outward_direction(EkCell end, EkCell before_end)
{
    if (end.x > before_end.x) return EK_RIGHT;
    if (end.x < before_end.x) return EK_LEFT;
    if (end.y > before_end.y) return EK_DOWN;
    return EK_UP;
}

static int ek_can_step(EkDirection d)
{
    int16_t nx = (int16_t)body[0].x;
    int16_t ny = (int16_t)body[0].y;
    uint32_t i;
    if (d == EK_RIGHT) nx++;
    else if (d == EK_LEFT) nx--;
    else if (d == EK_DOWN) ny++;
    else ny--;
    if (nx < 0 || nx >= (int16_t)EK_COLS ||
        ny < 0 || ny >= (int16_t)EK_ROWS) return 0;
    /* The last tail cell moves away during ordinary movement. */
    for (i = 0UL; i + 1UL < length; i++) {
        if (body[i].x == (uint8_t)nx && body[i].y == (uint8_t)ny)
            return 0;
    }
    return 1;
}

static void ek_direction_key(uint32_t key)
{
    EkDirection requested = direction;
    if (key & EK_JOY_UP)         requested = EK_UP;
    else if (key & EK_JOY_DOWN)  requested = EK_DOWN;
    else if (key & EK_JOY_LEFT)  requested = EK_LEFT;
    else if (key & EK_JOY_RIGHT) requested = EK_RIGHT;

    /* Opposite direction would immediately run into the snake's neck. */
    if (length > 1U && (((uint32_t)last_movement_direction + 2UL) & 3UL) == (uint32_t)requested)
        return;
    direction = requested;
}

static void ek_move_one_step(void)
{
    int16_t nx = (int16_t)body[0].x;
    int16_t ny = (int16_t)body[0].y;
    EkCell next;
    EkCell old_head = body[0];
    EkCell old_tail = body[length - 1U];
    EkCell old_before_tail = body[length - 2U];
    uint32_t i;
    uint32_t new_length;
    int eaten;
    EkDirection outward;

    if      (direction == EK_RIGHT) nx++;
    else if (direction == EK_LEFT)  nx--;
    else if (direction == EK_DOWN)  ny++;
    else                           ny--;

    if (nx < 0 || nx >= (int16_t)EK_COLS ||
        ny < 0 || ny >= (int16_t)EK_ROWS) {
        last_collision = EK_HIT_WALL;
        mode = EK_LOST;
        return;
    }
    next.x = (uint8_t)nx;
    next.y = (uint8_t)ny;
    eaten = ek_same(next, food);

    /* Normal movement may enter the current tail's tile because that
       tail leaves on this same move. Food lies outside the snake. */
    for (i = 0UL; i < length; i++) {
        if (ek_same(next, body[i]) &&
            (eaten || i != (uint32_t)length - 1UL)) {
            last_collision = EK_HIT_BODY;
            mode = EK_LOST;
            return;
        }
    }

    if (eaten) {
        /* Food triggers end swap and -1 body length:
           old [HEAD, B1, B2, ..., BEFORE_TAIL, TAIL] becomes
           new [TAIL, BEFORE_TAIL, ..., B2, B1].
           The old head is removed, and the food is consumed. Thus the
           body is still contiguous and shrinks by exactly one cell.
           New head starts at the previous tail. */
        new_length = (uint32_t)length - 1UL;
        outward = ek_outward_direction(old_tail, old_before_tail);
        for (i = 0UL; i < new_length; i++)
            reversal_body[i] = body[(uint32_t)length - 1UL - i];
        for (i = 0UL; i < new_length; i++)
            body[i] = reversal_body[i];
        length = (uint8_t)new_length;
        direction = outward;
        last_movement_direction = outward;
        /* This direction normally enters the free corridor. If the
           player's turns have blocked it, try a legal direction. */
        if (!ek_can_step(direction)) {
            for (i = 0UL; i < 4UL; i++) {
                EkDirection trial = (EkDirection)i;
                if (ek_can_step(trial)) {
                    direction = trial;
                    last_movement_direction = trial;
                    break;
                }
            }
        }
        score++;
        if (score > best_score) best_score = score;
        ekans_debug_score = score;
        ekans_debug_length = length;
        if (length == 1U) {
            mode = EK_WON;
            ek_draw_board();
            return;
        }
        move_interval_ms = EK_START_MS - (uint32_t)score * EK_SPEED_STEP;
        if (move_interval_ms < EK_MIN_MS) move_interval_ms = EK_MIN_MS;
        ek_new_food();
        ek_draw_board(); /* Redraw new head, erased old head and next food */
        last_step_ms = ek_millis();
        return;
    }

    /* Normal move: prepend next head, forget the moving tail. */
    ek_draw_cell(old_tail, Black);
    ek_draw_cell(old_head, Green);
    for (i = (uint32_t)length - 1UL; i > 0UL; i--)
        body[i] = body[i - 1UL];
    body[0] = next;
    ek_draw_cell(body[0], Yellow);
    last_movement_direction = direction;
}

void Ekans_Run(void)
{
    uint32_t key;
    uint32_t now;
    EkMode last_mode;

    ek_joystick_init();
    ek_timer_start();
    mode = EK_TITLE;
    last_mode = EK_PLAYING; /* Force initial screen draw. */

    for (;;) {
        now = ek_millis();
        key = ek_key_event();

        if (mode != last_mode) {
            if (mode == EK_TITLE) {
                ek_write_screen("Start with 180 cells.",
                                "Food: -1 cell, swap ends!",
                                "CENTER: START", "LEFT: EXIT");
            } else if (mode == EK_PAUSED) {
                ek_write_screen("GAME PAUSED", "CENTER: RESUME",
                                "UP: RESTART", "LEFT: EXIT");
            } else if (mode == EK_LOST) {
                ek_draw_game_over();
            } else if (mode == EK_WON) {
                ek_write_screen("YOU WIN! LENGTH IS ONE!",
                                "Only one head cell remains!",
                                "CENTER: PLAY AGAIN", "LEFT: EXIT");
            }
            last_mode = mode;
        }

        if (mode == EK_TITLE) {
            if (key & EK_JOY_CENTER) {
                ek_new_game();
                last_mode = EK_PLAYING;
            } else if (key & EK_JOY_LEFT) {
                break;
            }
        } else if (mode == EK_PLAYING) {
            if (key & EK_JOY_CENTER) {
                mode = EK_PAUSED;
            } else if (key != 0UL) {
                ek_direction_key(key);
            }
            if (mode == EK_PLAYING &&
                (uint32_t)(now - last_step_ms) >= move_interval_ms) {
                last_step_ms = now;
                ek_move_one_step();
            }
        } else if (mode == EK_PAUSED) {
            if (key & EK_JOY_CENTER) {
                mode = EK_PLAYING;
                ek_draw_board();
                last_mode = EK_PLAYING;
                last_step_ms = ek_millis();
            } else if (key & EK_JOY_UP) {
                ek_new_game();
                last_mode = EK_PLAYING;
            } else if (key & EK_JOY_LEFT) {
                break;
            }
        } else { /* Lost or Won */
            if (key & EK_JOY_CENTER) {
                ek_new_game();
                last_mode = EK_PLAYING;
            } else if (key & EK_JOY_LEFT) {
                break;
            }
        }
        ekans_debug_mode = (uint32_t)mode;
    }

    ek_timer_stop();
    /* Caller redraws its own display, e.g. the MediaCenter menu. */
}
