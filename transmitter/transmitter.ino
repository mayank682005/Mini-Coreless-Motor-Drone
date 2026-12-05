#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>

const uint64_t pipeOut = 0xE8E8F0F0E1LL;
RF24 radio(9, 10);

struct datapack {
  uint8_t  toggle;
  uint16_t throttle;
  uint16_t yaw;
  uint16_t pitch;
  uint16_t roll;
  uint16_t pot;
} __attribute__((packed));

datapack data;

// Maps a raw joystick reading to outMin..outMax with the calibrated middle at outMid
int mapJoy(int val, int lower, int middle, int upper, bool reverse,
           int outMin, int outMid, int outMax)
{
  val = constrain(val, lower, upper);
  int out;
  if (val < middle) out = map(val, lower, middle, outMin, outMid);
  else              out = map(val, middle, upper, outMid, outMax);
  if (abs(out - outMid) < 8) out = outMid;               // small deadband
  return reverse ? (outMin + outMax - out) : out;
}

void setup()
{
  radio.begin();
  radio.openWritingPipe(pipeOut);
  radio.setPALevel(RF24_PA_LOW);
  radio.stopListening();

  pinMode(5, INPUT_PULLUP);
  pinMode(3, INPUT_PULLUP);
}

void loop()
{
  data.throttle = mapJoy(analogRead(A3), 13, 524, 1015, true, 1030, 1515, 2000);
  data.yaw      = mapJoy(analogRead(A1), 50, 505, 1020, true, 1000, 1500, 2000);
  data.pitch    = mapJoy(analogRead(A2), 12, 544, 1021, true, 1000, 1500, 2000);
  data.roll     = mapJoy(analogRead(A6), 34, 522, 1020, true, 1000, 1500, 2000);
  data.toggle   = !digitalRead(5);
  data.pot      = digitalRead(3) ? 2000 : 1000;

  radio.write(&data, sizeof(data));
  delay(4);
}
