/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* S9U: the Samsung Book Cover Keyboard's packets (STM32 pogo controller of the Galaxy Tab S9 Ultra) as the reports of the sheng cover's
 * HID device (KeyboardCover.cpp): keyboard report 5, consumer report 6 and touchpad report 0x19. This is the codec only: no I/O.
 * Packet layouts: agcarbajo/ubuntu-galaxy-tab-s9-ultra kernel/drivers/samsung_stm32_pogo.c (d367c3c51f) and an I2C trace of the cover
 * on the tablet under Ubuntu (hw/pogo/i2c-trace-20261113.txt). */
#ifndef S9U_POGO_H
#define S9U_POGO_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define POGO_KEYBOARD_ID 0x05u
#define POGO_CONSUMER_ID 0x06u
#define POGO_TOUCHPAD_ID 0x19u
#define POGO_KEYBOARD_REPORT 9u      /* ID, modifiers, reserved, six usages */
#define POGO_CONSUMER_REPORT 3u      /* ID, one 16-bit usage */
#define POGO_TOUCHPAD_REPORT 21u     /* ID, buttons, three fingers of {flags, contact id, X, Y}, contact count */
#define POGO_TOUCHPAD_FRAME 22u      /* the controller's frame: status le16, count, button, three points of {X, Y, major, flags} */

/* What pogo_key_event changed. */
#define POGO_KEYS_KEYBOARD 1u
#define POGO_KEYS_CONSUMER 2u
#define POGO_KEYS_UNMAPPED 4u        /* a key code with no keyboard or consumer usage (Samsung's own keys above 255) */
#define POGO_KEYS_IGNORED 8u         /* the idle sentinels 0xffff and 0x7fff, or code 0 */
#define POGO_KEYS_OVERFLOW 16u       /* a seventh key held: not sent */

struct pogo_keys {
    uint8_t mods;
    uint8_t keys[6];
    uint16_t consumer;
};

void pogo_keys_reset(struct pogo_keys *state);
/* One key event of a keys packet: Linux key code in bits 14:0, bit 15 set while pressed. */
unsigned pogo_key_event(struct pogo_keys *state, uint16_t event);
void pogo_keyboard_report(const struct pogo_keys *state, uint8_t out[POGO_KEYBOARD_REPORT]);
void pogo_consumer_report(const struct pogo_keys *state, uint8_t out[POGO_CONSUMER_REPORT]);
/* The HID keyboard usage of a Linux key code (0 none) and its consumer usage (0 none). */
uint8_t pogo_keyboard_usage(unsigned code);
uint16_t pogo_consumer_usage(unsigned code);

/* The touchpad's dimensions by the cover's model byte (Samsung stm32_pogo_touchpad_v3.c as the Ubuntu driver copies them); 0 for a
 * cover without a touchpad. */
void pogo_touchpad_size(uint8_t model, uint16_t *max_x, uint16_t *max_y);
/* One controller frame as the HID device's touchpad report. Contacts keep their slot as contact id; X doubles (15 counts per mm here,
 * the report's pointer conversion assumes about 32) and Y is counted from the far edge (the frame's Y grows toward the user, the
 * report's away from the user). *button holds the click between frames that do not carry it (status bit 15). Returns the touching
 * contacts, or -1 for a malformed frame (wrong length, more than three contacts, a contact outside max_x x max_y). */
int pogo_touchpad_report(const uint8_t *frame, uint32_t length, uint16_t max_x, uint16_t max_y, uint8_t *button,
                         uint8_t out[POGO_TOUCHPAD_REPORT]);

#ifdef __cplusplus
}
#endif
#endif
