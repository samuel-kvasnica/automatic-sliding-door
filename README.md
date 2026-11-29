The goal of this project is to transform a manual sliding door into a motorized, automated system.

**How it works**
When the IR sensor detects movement, an ESP32 WROOM drives a NEMA 23 stepper motor via a DM542 driver and GT2 belt transmission to open the door smoothly. To handle the door's inertia safely and protect the door from collisions, I designed a simple door location tracking mechanism consisting of Hall effect (with magnets on doors) sensors that trigger deceleration zones before the door reaches the end limit switches s.
