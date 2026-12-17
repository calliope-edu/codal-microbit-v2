// The program `.obeya/build.sh main` builds when it is given no other: it exercises a few
// parts of the codal-microbit-v2 target (display, buttons, accelerometer, thermometer,
// microphone level) and tells over serial (115200 baud) what it sees, so a run on the
// Calliope mini 3 can be read without looking at the board.
#include "MicroBit.h"

MicroBit uBit;

static void onButton(MicroBitEvent e)
{
    const char *name = e.source == DEVICE_ID_BUTTON_A ? "A" : e.source == DEVICE_ID_BUTTON_B ? "B" : "A+B";
    uBit.serial.printf("button %s pressed\r\n", name);
    uBit.display.printAsync(name);
}

int main()
{
    uBit.init();
    uBit.serial.printf("\r\ncodal-microbit-v2 check: started\r\n");

    uBit.messageBus.listen(DEVICE_ID_BUTTON_A, DEVICE_BUTTON_EVT_CLICK, onButton);
    uBit.messageBus.listen(DEVICE_ID_BUTTON_B, DEVICE_BUTTON_EVT_CLICK, onButton);
    uBit.messageBus.listen(DEVICE_ID_BUTTON_AB, DEVICE_BUTTON_EVT_CLICK, onButton);

    uBit.display.scroll("MINI 3");

    while (true)
    {
        uBit.serial.printf("uptime %d s, temperature %d C, sound %d dB, accel x=%d y=%d z=%d mg\r\n",
                           (int)(system_timer_current_time() / 1000), uBit.thermometer.getTemperature(),
                           (int)uBit.audio.levelSPL->getValue(),
                           uBit.accelerometer.getX(), uBit.accelerometer.getY(), uBit.accelerometer.getZ());
        uBit.sleep(1000);
    }
}
