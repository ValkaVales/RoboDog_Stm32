#pragma once

#include <stddef.h>


// A log line made short enough for one line of the screen - the UART keeps the full one.
//
// The error lines on the screen are FONT_7_10, 45 characters across the 320 px of the landscape screen. Every logErr() goes there
// (ErrorLog, via the Dbg error hook), and most of them were written for the UART: "LegActuatorsGim: Front Right abduction (CAN1 #5)
// - no fresh encoder data within 500 ms" is 86 characters. Here, in this order:
//   1. names: "Front Right" -> "FR", "abduction" -> "Abd", "hip" -> "Hip", "knee" -> "Knee"; " (CAN1 #5)" goes (the screen names the leg
//      and the joint - that is where the plug is); "leg FR" -> "FR";
//   2. who said it: "RobotDog: ", "Startup: ", "LegActuatorsGim: " ... go, "LegCalibration: " -> "Calib: ", a file path -> its name;
//   3. a few long words: "heartbeat" -> "HB", "encoder" -> "enc";
//   4. runs of spaces -> one space, " -- " -> " - ";
//   5. still too long: the explanation goes, from the end - the part after the last " - ", "; ", ". " or "! ", as long as at least
//      16 characters are left: "FR Abd: no fresh enc data (age 612 ms) - can NOT align" -> "FR Abd: no fresh enc data (age 612 ms)";
//      then a "(...)" detail at the very end - never one that names a leg: "... (age 612 ms)" goes, "... (FR)" stays;
//   6. still too long: cut, and the last character is '~' (it went on).
// So a message for the screen says the essential first - who, what - and the rest after " - " or in brackets at the end.
//
// Only ever shortens, in place, in one buffer on the stack: safe in the error hook, which may run in an interrupt.
void compactForScreen( char const* in, char* out, size_t out_size, size_t max_chars );
