#include <stdint.h>
#include "GLCD.h"
#include "Gallery.h"

/* GIMP exports contain static const pixel arrays and must be included
 * in one C translation unit. Do NOT separately compile photo1.c ... photo10.c.
 */
#include "photo1.c"
#include "photo2.c"
#include "photo4.c"
#include "photo5.c"
#include "photo6.c"


#define IMAGE_COUNT 5U
#define GALLERY_JOY_CENTER (1UL << 20)
#define GALLERY_JOY_RIGHT  (1UL << 24)
#define GALLERY_JOY_LEFT   (1UL << 26)

typedef struct {
    unsigned int width;
    unsigned int height;
    unsigned char *pixels;
} GalleryImage;

static const GalleryImage gallery_images[IMAGE_COUNT] = {
    {PHOTO1_WIDTH, PHOTO1_HEIGHT, PHOTO1_PIXEL_DATA},
    {PHOTO2_WIDTH, PHOTO2_HEIGHT, PHOTO2_PIXEL_DATA},
    {PHOTO4_WIDTH, PHOTO4_HEIGHT, PHOTO4_PIXEL_DATA},
    {PHOTO5_WIDTH, PHOTO5_HEIGHT, PHOTO5_PIXEL_DATA},
    {PHOTO6_WIDTH, PHOTO6_HEIGHT, PHOTO6_PIXEL_DATA},
};

static void Gallery_Draw(unsigned int index)
{
    const GalleryImage *image = &gallery_images[index];
    unsigned int x = (320U - image->width) / 2U;
    unsigned int y = (240U - image->height) / 2U;

    GLCD_Clear(White);
    GLCD_Bitmap(x, y, image->width, image->height, image->pixels);
	
		GLCD_SetBackColor(White); 
		GLCD_SetTextColor(Black); 
		GLCD_DisplayString(9, 0, 1, (unsigned char *)"Center: Exit"); 
}

void Gallery_Run(uint32_t (*read_joystick)(void))
{
    unsigned int index = 0U;
    uint32_t key;

    if (read_joystick == 0) {
        return;
    }

    Gallery_Draw(index);
    for (;;) {
        key = read_joystick();

        if (key & GALLERY_JOY_CENTER) {
            /* Caller redraws the main menu on return. */
            return;
        }
        else if (key & GALLERY_JOY_RIGHT) {
            index = (index + 1U) % IMAGE_COUNT;
            Gallery_Draw(index);
        }
        else if (key & GALLERY_JOY_LEFT) {
            index = (index + IMAGE_COUNT - 1U) % IMAGE_COUNT;
            Gallery_Draw(index);
        }
    }
}
