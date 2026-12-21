#ifndef PHC_DISPLAY_H
#define PHC_DISPLAY_H
#include <stdint.h>

void Display_Reset(void);
void Display_Receive(uint8_t byte);
void Display_Process(uint8_t keys);
#endif
