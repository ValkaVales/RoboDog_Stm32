#pragma once

#include "PhysicalUI/phys_button.h"


class PhysUiCallback
{
public:
  virtual void onLeft_ButtonPressed () = 0;
  virtual void onRight_ButtonPressed() = 0;
  virtual void onOk_ButtonPressed   () = 0;
};


class PhysicalUi
{
private:
  PhysUiCallback & callback;

  PhysButton but_left;
  PhysButton but_right;
  PhysButton but_ok;

public:
  PhysicalUi( PhysUiCallback & callback );
  ~PhysicalUi();

  void update();
};

