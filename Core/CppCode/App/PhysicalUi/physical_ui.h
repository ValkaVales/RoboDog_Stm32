#pragma once

#include "PhysicalUI/phys_button.h"


class PhysUiCallback
{
public:
  virtual void onLeft_ButtonPressed () = 0;
  virtual void onRight_ButtonPressed() = 0;
  virtual void onOk_ButtonPressed   () = 0;

  // Any two buttons (or all three) held together. Once per hold.
  virtual void onStop_ButtonsPressed() = 0;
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

public:
  PhysicalUi( PhysUiCallback & callback );
  ~PhysicalUi();

  void update();
};

