#pragma once

#include "PhysicalUI/phys_button.h"


class PhysUiCallback
{
public:
  virtual void onLeft_ButtonPressed () = 0;
  virtual void onRight_ButtonPressed() = 0;
  virtual void onOk_ButtonPressed   () = 0; // OK acts when it is RELEASED - see PhysicalUi::ok_pending

  // Any two buttons (or all three) held together. Once per hold.
  virtual void onStop_ButtonsPressed() = 0;

  // One button (any) held alone for LONG_PRESS_POLLS. Once per hold; an OK held that long does not act as OK.
  virtual void onLong_ButtonHeld() = 0;
};


class PhysicalUi
{
private:
  PhysUiCallback & callback;

  PhysButton but_left;
  PhysButton but_right;
  PhysButton but_ok;

  // Two buttons together = the stop. They must stay together for this many update() calls in a row - 8 calls at the 20 ms
  // of OperatorUI::BUTTONS_POLL_MS = 160 ms. Not a debounce (the buttons have an RC filter): it is what tells "held together"
  // from two fingers overlapping for a moment while stepping through the menu. A stop by mistake costs a power cycle.
  static const u8 STOP_HOLD_POLLS = 8;
  u8 stop_hold_polls = 0;

  // One button held alone this long = the long press: 100 calls at 20 ms = 2 s. The polls restart at every new press,
  // so going from one button straight to another does not add up.
  static const u16 LONG_PRESS_POLLS = 100;
  u16  long_polls = 0;
  bool long_done  = false; // the long press (or the stop) has fired for this hold: nothing more until all buttons are up

  // OK acts on release, not on press: held on, it becomes the long press (the safe stand) and must not first start
  // whatever the menu shows; joined by a second button, it becomes the stop and must not act either.
  // Left and Right still act on press: they only move the menu cursor.
  bool ok_pending = false;

public:
  PhysicalUi( PhysUiCallback & callback );
  ~PhysicalUi();

  void update();
};

