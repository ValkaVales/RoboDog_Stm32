#pragma once

#include "Display/UI/ui_background.h"
#include "Display/UI/ui_text.h"
#include "Display/UI/ui_button.h"
#include "RobotDog/dog_consts.h"


class UiController
{
private:
  MyGraphics & gr;

  UiBackground background;
  UiText txt_title;

  UiText txt_current_mode;
  UiText txt_desired_mode;

public:
  UiController( MyGraphics & gr, bool show = false );
  ~UiController();

  void redraw( bool force_redraw_bk = false );
  void redrawAllDirect( bool force_redraw_bk = false );

  void redrawCurrentMode( RobotMovingMode current_mode );
  void redrawDesiredMode( RobotMovingMode desired_mode );

private:
  static char const* modeName( RobotMovingMode mode );
};

