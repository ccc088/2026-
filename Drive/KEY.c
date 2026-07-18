 #include "KEY.h"

unsigned char Key_Read(void)
{
    unsigned char temp = 0;
    if (DL_GPIO_readPins(GPIO_KEY_PORT, GPIO_KEY_PIN_key1_PIN) == 0) temp |= 0x01;
    if (DL_GPIO_readPins(GPIO_KEY_PORT, GPIO_KEY_PIN_key2_PIN) == 0) temp |= 0x02;
    if (DL_GPIO_readPins(GPIO_KEY_PORT, GPIO_KEY_PIN_key3_PIN) == 0) temp |= 0x04;
    return temp;
}
