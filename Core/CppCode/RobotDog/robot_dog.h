#pragma once

#include "robot_dog_config.h"
#include "robot_dog_leg.h"
#include "gait_generator.h"
#include "simple_jump.h"
#include "slow_squat.h"
#include "straight_legs.h"
#include "leg_calibration.h"
#include "zero_calibration.h"
#include "init_progress.h"
#include <array>

using namespace zygo;


// Per-leg actuator wiring. LegActuators::Setup is platform-specific:
// ready-made sim motor controllers on PC, CAN bus / node ids / angle addons on stm32.
struct RobotDogSetup
{
  LegActuators::Setup leg_fl; // front-left
  LegActuators::Setup leg_fr; // front-right
  LegActuators::Setup leg_rl; // rear-left
  LegActuators::Setup leg_rr; // rear-right

  // Leg length trims, mm, + = longer, order FL, FR, RL, RR (see RobotDog_Leg::setLengthTrimMm()).
  // What the leg calibration on the floor (RobotMovingMode::LEG_CALIBRATION) finds and prints; plausible up to +-MAX_LEG_LENGTH_TRIM_MM.
  Real leg_length_trim_mm[LEGS_COUNT] = { 0.0f, 0.0f, 0.0f, 0.0f };
};


// Pure controller: gaits, IK, jumps. Knows NOTHING about the physics world or the CAN bus - all of that is hidden behind LegActuators.
// On PC it is owned by RobotDogSim (which also builds the simulated plant), on stm32 it is created directly (see robot_dog_wiring_example.cpp).
class RobotDog
{
private:
  RobotDogConfig config; // must stay before the legs: they are initialized from it

  GaitGenerator gait;

  RobotMovingMode moving_mode;

  RobotDog_Leg leg_fl; // front-left
  RobotDog_Leg leg_fr; // front-right
  RobotDog_Leg leg_rl; // rear-left
  RobotDog_Leg leg_rr; // rear-right

  std::array<RobotDog_Leg*, LEGS_COUNT> legs; // fl, fr, rl, rr - for the startup phases, which run across all legs

  SimpleJumpController simple_jump_controller;
  SlowSquatController  slow_squat_controller;
  StraightLegsController straight_legs_controller;
  LegCalibrationController leg_calibration_controller;
  ZeroCalibrationController zero_calibration_controller;

#if defined(DOG_PLATFORM_STM32)
  // Motor currents sampled at the bottom of every squat (see sampleSquatCurrents()).
  bool squat_iq_pending    = false;
  u32  squat_iq_request_ms = 0;

  // After a fault: the IDLE request is repeated until every drive confirms it (see serviceFault()).
  u32  disarm_retry_ms     = 0;
  u32  disarm_report_ms    = 0;
  bool disarm_confirmed    = false;
#endif

  // The controller has stopped for good: updateController() only lowers the body (fault_landing) and then keeps the drives in IDLE.
  // Either something failed (is_faulted too) or the robot was asked to lie down (requestLieDown()).
  bool is_stopped;
  bool is_faulted;
  bool drives_released = false; // releaseDrives(): the STM32 leaves the drives alone (USB work)
  bool init_completed; // init() has succeeded: the robot is armed and standing (what a soft landing needs)
  double dt_sum_s;

  // The start-up's audience (setInitProgress()) and what it has been told about every drive, so that only changes go out.
  InitProgress*  init_progress = nullptr;
  InitMotorState init_shown[LEGS_COUNT][3];
  bool           init_error_shown = false; // a failure of the start-up has been put on its screen already

  // What latched the fault: "what (leg X)". Empty while not faulted. For the operator screen.
  char last_error[96];
  char last_error_what[48]; // the same in two parts, for a screen line that has no room for the whole of it
  char last_error_leg [16]; // "-" = not leg-specific

  char lie_down_reason [16]; // who asked for the lie down ("operator", "battery"...); "" = nobody did
  char hold_only_reason[24]; // see restrictToHold(); "" = no restriction

  // Runtime mode switch (requestMovingMode()): every switch first brings all feet to the stand pose,
  // because that is exactly where the init of every mode expects the robot to be.
  struct ModeTransition
  {
    // Leaving a running gait (see beginGaitStop()): the stride fades out, every foot steps to its neutral point,
    // and the feet go to the stand only right after a touchdown - all four feet down, the body still.
    // Leaving the straight legs: the knees bend back to the stand pose first (StraightLegsController::returnToStand()).
    bool            pending = false;
    double          pending_deadline_s = 0.0;    // no such moment by then (a gait without a four-feet window) - go anyway
    bool            leg_settled  [LEGS_COUNT];   // the leg has landed since the stride reached zero
    bool            leg_was_swing[LEGS_COUNT];

    bool            active = false;              // the feet are travelling to the stand pose (HOLD meanwhile)
    RobotMovingMode target = RobotMovingMode::HOLD;
    bool            set_gait    = false;         // target is the gait: start it with target_gait (else with the params it has)
    DogGaitType     target_gait = DogGaitType::CUSTOM;
    double          start_time_s = 0.0;
    double          duration_s   = 0.0;
    double          settle_s     = 0.0;          // then the robot stands still in the stand this long before the target starts
    bool            resettle     = false;        // HOLD after a gait: in the stand, the feet are put down once more, one by one (FootResettle)
    Vector3         start_foot_m[LEGS_COUNT]; // leg-local, where every foot was commanded when the switch began
    Real            start_weight[LEGS_COUNT];    // support weights at that moment; ramped to 1 together with the move
  } transition;

  // After a gait has stopped in HOLD the feet stand where the floor caught them - not quite where the stand pose puts them - and the legs
  // push against each other through the floor. The logs of 2026-11-25: Hold right after walk-max took 42 A in all (30 after the leg
  // calibration), the abductions alone 12.6 A instead of 2.6...5.3 (three of them held ~2 deg off their targets: the feet ~10 mm inward),
  // the rear-left hip and knee 3...4 deg (walk-max's rear feet stand 20 mm forward, and the move to the stand pulls them back over the
  // floor). The leg calibration lifts every foot, and the Hold after it was quiet. So: every foot in turn - the body first moves away from it, onto the
  // other three, as in the safe gaits - is unloaded, lifted by RobotDogConfig::hold_resettle_lift_m and put down again exactly at
  // its stand point; in the air it springs back to where it is commanded, so it lands with nothing to push against.
  // Part of the switch to HOLD (transition.active all the time): the screen says "last steps -> Hold". About 9.5 s.
  // Hold asked for again on the way (a long press) cuts it short: the foot in hand is put down, the body returns to the middle.
  // Another mode asked for: the same, then that mode starts.
  struct FootResettle
  {
    enum class Phase : u8 { IDLE, SHIFT, UNLOAD, LIFT, AIR, LOWER, LOAD, CENTRE, DONE };
    Phase   phase = Phase::IDLE;
    double  phase_start_s = 0.0;
    int     leg_k = 0;                 // position in the order of the legs (see RESETTLE_ORDER in robot_dog.cpp)
    int     swing = -1;                // the leg being unloaded, lifted, put down; -1 = none
    Vector3 shift_from_m;              // the body shift as an offset of every foot target (+x = the feet forward = the body back):
    Vector3 shift_to_m;                //   where the move in progress starts and ends,
    Vector3 shift_m;                   //   and where it is now
    Real    swing_dz_m = 0.0f;         // the swing foot above its stand point
    Real    weight[LEGS_COUNT];        // gravity feed-forward share of every leg, 0..1 (legSupportWeight())
    bool    stop_requested = false;    // the foot in hand is put down, the body centred, and that is all
    double  done_time_s = 0.0;
  } resettle;

  // Soft landing after a run-time fault (see startFaultLanding()): the body is lowered before the drives are released.
  // An asked-for lie down (requestLieDown()) is exactly the same way down - only nothing has failed.
  // Three stages on one clock: PLANT - a foot that was in the air comes straight down to the others;
  // LOWER - all feet are pulled up towards the body (and shifted along it, see RobotDogConfig::fault_landing_max_shift_m);
  // SETTLE - the pose is held while the gravity feed-forward fades out. Then every drive goes IDLE.
  struct FaultLanding
  {
    bool    active = false;
    bool    replan = false;            // a leg has dropped out: plan again, for those that are left
    double  first_start_time_s = 0.0;  // when the fault came (the plan below may be a later one)
    double  start_time_s      = 0.0;
    double  plant_duration_s  = 0.0;   // 0 = nothing to plant
    double  lower_duration_s  = 0.0;   // 0 = the feet cannot come up at all
    double  settle_duration_s = 0.0;
    bool    follows     [LEGS_COUNT];  // the leg still takes part; a leg that cannot is left holding where it is
    Vector3 start_foot_m[LEGS_COUNT];  // leg-local: where the foot was commanded when the fault came
    Vector3 plant_foot_m[LEGS_COUNT];  // the same point on the ground plane
    Vector3 end_foot_m  [LEGS_COUNT];  // pulled up, shifted
    Real    start_weight[LEGS_COUNT];  // support weights when the plan was made; a planted foot ramps to 1
    Real    ff_level = 0.0f;           // the feed-forward level when the plan was made
    Real    cur_weight  [LEGS_COUNT];  // ... and as of the last tick: where a new plan starts from
    Real    cur_ff_level = 0.0f;
  } fault_landing;

  // The gait does not start where the stand ends (other height, feet at their step positions):
  // after a runtime switch its foot targets are blended in from the stand pose (see enterMode()).
  bool   gait_blend_active = false;
  double gait_blend_start_s = 0.0;
  double gait_blend_duration_s = 1.5;
  double gait_auto_stop_s = 0.0; // a burst gait (walk-fast) begins its stop at this time by itself; 0 = none

  // Slip-free stride fade (see correctStrideFade()): horizontal offset of every foot on top of the gait's target.
  struct StrideFadeState
  {
    Real   offset_x [LEGS_COUNT];
    Real   offset_y [LEGS_COUNT];
    Real   liftoff_x[LEGS_COUNT]; // the offset at lift-off; it fades out during the swing
    Real   liftoff_y[LEGS_COUNT];
    bool   was_swing[LEGS_COUNT];
    Real   prev_scale;
    bool   valid = false;
  } stride_fade;

  // Gravity feed-forward fade level, 0..1 (see updateGravityFeedForward()).
  Real gravity_ff_level;
  bool gravity_ff_reported; // the torques are logged once each time the fade-in completes

  // The velocity command the gait is asked to realize.
  // Used to be a local built fresh at every updateController() call and hard-wired to zero.
  GaitCommand gait_command;

  // Residual joint offsets, radians, added to the IK result before the command goes to the motors: [leg][q0,q1,q2], leg order FL, FR, RL, RR (DogLegId).
  //
  // This is the injection point for a learned policy.
  // Training a locomotion policy to output absolute joint angles means it must first rediscover walking from nothing.
  // Adding a small correction on top of a gait that already works means a randomly initialized policy IS that working gait with a slight tremor.
  // 
  // The result is the same controller either way, but one trains in an hour and the other does not train at all.
  Real joint_offsets_rad[JOINTS_COUNT];
  bool has_joint_offsets;

public:
  RobotDog( RobotDogSetup const& setup, RobotDogConfig const& config, RobotMovingMode moving_mode );
  ~RobotDog();

  bool init();

  // Who is shown the start-up as it goes (init() calls it from inside, drive by drive); nullptr = nobody. Set before init().
  void setInitProgress( InitProgress* progress ) { init_progress = progress; }

  // Back to the state right after init():
  // clears the fault latch, the accumulated time, the gait generator, the jump controller, the velocity command and the residual offsets.
  // MUST be called on every RL episode reset, together with PhysicsWorld::restoreState().
  //
  // is_faulted is the important one: once latched, updateController() returns immediately and FOREVER.
  // In a training run that shows up as a policy that silently stops learning.
  // 
  // start_time_s seeds the controller clock, i.e. WHERE IN THE STEP CYCLE the episode begins.
  // Randomizing it across episodes is what stops a policy from silently learning "the episode always starts with the front-left foot lifting".
  void reset( double start_time_s = 0.0 );

  bool isFaulted() const { return is_faulted; }

  // Stopped, but the drives are still on: the body is being lowered (RobotDogConfig::fault_landing_*). A few seconds, then IDLE.
  bool isLanding() const { return fault_landing.active; }

  // Stopped for good, one way or the other - a fault or a lie down that was asked for.
  // Only reset() (the simulator) or a power cycle (the real robot) starts it again.
  bool isStopped() const { return is_stopped; }

  // Asked to lie down and nothing has failed: on the way down (isLanding()) or already down, drives off.
  bool isLyingDown() const { return is_stopped && !is_faulted; }

  // After a stop the drives are watched: IDLE is repeated to any of them that is not IDLE (serviceFault()), the guards keep polling them,
  // the fault loop asks them for its DRIVE DATA. releaseDrives() ends ALL of that - nothing more goes out on the motor buses, and the drives
  // can be worked with over USB (odrivetool: closed loop, a sweep) without being knocked back to IDLE every 250 ms.
  // keepDrivesIdle() returns to the watching: IDLE to every drive at once, then repeated until each confirms it.
  // releaseDrives() only when stopped and lowered (isStopped() && !isLanding()) - false otherwise. The two buttons take the drives back too.
  bool releaseDrives();
  void keepDrivesIdle();
  bool drivesReleased() const { return drives_released; }
  char const* lieDownReason() const { return lie_down_reason; }

  // The stop for the operator and for the guards (battery, motor load): the body is lowered exactly as after a fault,
  // then every drive goes IDLE. From any mode and AT ONCE - a walk is not finished first, so this is the emergency stop as well.
  // If the body cannot be lowered (fault_landing_enabled is off, no leg can do it) the drives are released right away: asked to stop, it stops.
  // 'why' is one word for the log and the screen. False if the robot is faulted or has never been started.
  bool requestLieDown( char const* why );

  // Stops AT ONCE, without lowering the body: every drive to IDLE (repeated until confirmed), latched as a fault with 'why' as its cause.
  // For bench code that moves the legs itself, with the robot in the air (TestMotors/joint_sweep_test) - there a leg that hit something
  // must be let go, not moved any further. On the floor this is the old hard drop: use requestLieDown() there.
  void abortNow( char const* why );

  // Walking and the exercises off - e.g. the battery is low: the robot goes back to HOLD (finishing its steps first)
  // and refuses every other mode until this is lifted with nullptr. 'why' is a few words for the log and the screen.
  void restrictToHold( char const* why );
  char const* holdOnlyReason() const { return hold_only_reason; } // "" = not restricted

  RobotMovingMode movingMode() const { return moving_mode; }

  // RAW switch: only changes the mode variable - no transition, no init of the new mode.
  // Fine for the constructor-time choice and for RL; at run time use requestMovingMode().
  void setMovingMode( RobotMovingMode mode );

  // Safe switch at run time (buttons, a remote): all feet first move to the stand pose (HOLD meanwhile),
  // then the new mode is started exactly as init() would start it - the squat and the jump from the stand, the gait blended in.
  // Out of a running gait the robot first finishes its steps (see beginGaitStop()), which takes up to ~2.5 step periods;
  // out of the straight legs it first bends the knees back to the stand pose (about 2 s).
  // A request during a transition retargets it. Refused when faulted.
  //
  // requestMovingMode( PHASE_BASED_PARAMETRIC ) starts the gait with the params the generator already has;
  // requestGait() starts it with a preset. Another gait while walking = stop, stand, start the new one.
  bool requestMovingMode( RobotMovingMode mode );
  bool requestGait( DogGaitType type );
  bool isChangingMode() const { return transition.pending || transition.active; }
  // Leaving a gait, still walking (see beginGaitStop()) - or leaving the leg calibration, which finishes the step it is in -
  // or, already in the stand after a gait, putting the feet down once more (see FootResettle).
  bool isFinishingSteps() const
  {
    return ( transition.pending && ( moving_mode == RobotMovingMode::PHASE_BASED_PARAMETRIC || moving_mode == RobotMovingMode::LEG_CALIBRATION
                                  || moving_mode == RobotMovingMode::ZERO_CALIBRATION ) )
        || ( transition.active && resettle.phase != FootResettle::Phase::IDLE && resettle.phase != FootResettle::Phase::DONE );
  }
  // On the way into HOLD after a gait, with the feet still to be put down once more (or being put down): see FootResettle.
  // Hold asked for once more cuts that short (and from then on this is false: the foot in hand is only being put down).
  bool isSettlingFeet() const
  {
    return transition.active && transition.target == RobotMovingMode::HOLD
        && ( transition.resettle || ( resettle.phase != FootResettle::Phase::IDLE && resettle.phase != FootResettle::Phase::DONE && !resettle.stop_requested ) );
  }
  RobotMovingMode requestedMode() const { return isChangingMode() ? transition.target : moving_mode; }

  DogGaitType gaitType() const { return gait.targetParams().gait_type; }
  DogGaitType requestedGait() const { return ( isChangingMode() && transition.set_gait ) ? transition.target_gait : gaitType(); }

  // The zero calibration (RobotMovingMode::ZERO_CALIBRATION): its results (resultsVersion() grows with every new set) for the screen.
  ZeroCalibrationController const& zeroCalibration() const { return zero_calibration_controller; }

  // A line for the operator from the mode that runs: its progress, or what to do now ("hang 1.0 kg on each foot, OK"). "" = nothing.
  // operatorPromptVersion() changes whenever the text does.
  char const* operatorPrompt() const;
  int operatorPromptVersion() const { return zero_calibration_controller.statusVersion(); }

  // "" while healthy; after a fault - what failed and on which leg.
  char const* lastError() const { return last_error; }
  char const* lastErrorWhat() const { return last_error_what; }
  char const* lastErrorLeg () const { return last_error_leg; } // the leg's name; "-" = not leg-specific
  RobotDogConfig const& cfg() const { return config; }

  GaitGenerator      & gaitGenerator()       { return gait; }
  GaitGenerator const& gaitGenerator() const { return gait; }

  RobotDog_Leg      & legFL()       { return leg_fl; }
  RobotDog_Leg      & legFR()       { return leg_fr; }
  RobotDog_Leg      & legRL()       { return leg_rl; }
  RobotDog_Leg      & legRR()       { return leg_rr; }

  RobotDog_Leg const& legFL() const { return leg_fl; }
  RobotDog_Leg const& legFR() const { return leg_fr; }
  RobotDog_Leg const& legRL() const { return leg_rl; }
  RobotDog_Leg const& legRR() const { return leg_rr; }

  void setGaitType( DogGaitType type );
  void setGaitTypeHard( DogGaitType type ); // no blend; for an episode reset
  void setGaitParams( GaitParams const& params ); // smooth transition to arbitrary params

  GaitCommand const& gaitCommand() const { return gait_command; }
  void setGaitCommand( GaitCommand const& cmd ) { gait_command = cmd; }

  // offsets_rad - 12 values, [leg][q0,q1,q2], leg order FL, FR, RL, RR; nullptr clears them.
  // Applied AFTER inverse kinematics and then clamped to the joint limits, so a policy can never command a pose the leg cannot reach
  // (and can never trip the limit check that disarms the robot).
  void setJointOffsetsRad( Real const* offsets_rad, int joints_count );
  void clearJointOffsets() { setJointOffsetsRad( nullptr, JOINTS_COUNT ); }

  // Simulation time this controller has accumulated, in seconds.
  // This is the time base the gait phase runs on - see the note on myGlobalTime() in the .cpp.
  double controllerTime() const { return dt_sum_s; }

  // dt is used only by the simulated motors; on stm32 you may pass 0.
  bool updateController( Real dt );

  void disarmAllLegs();

  // After a stop (a fault, a lie down) the drives get their IDLE request ONCE. If that frame is lost - the TX FIFO was full,
  // the bus was in bus-off at that very moment - the drive stays in closed loop, holding its last target, while the screen says "disarmed".
  // This repeats the request a few times a second to every drive whose heartbeat does not show IDLE, and reports the outcome.
  // updateController() calls it by itself once stopped; a loop that no longer calls updateController() (App::faultLoop) calls it directly.
  // Does nothing while the robot is healthy, and nothing at all in the simulator.
  void serviceFault();

  // For App::faultLoop(): the drives are limp (IDLE) there, the legs can be turned by hand from stop to stop. STM32 only (nothing on the PC).
  void trackDriveAngles();      // often (every ~20 ms): the smallest and the largest joint angle every drive has shown so far
  void logDriveAnglesTable();   // UART: one line per leg, every drive's own angle -> joint angle
  void logDriveAngleRanges();   // UART: one line per leg, what trackDriveAngles() has seen
  // The DRIVE DATA table: what the drives themselves say. request...() sends read-only RTR requests (bus voltage, error registers),
  // log...() - a few hundred ms later - prints one line per drive: the raw encoder frame, the heartbeat, the answers.
  void requestDriveDiagnostics();
  void logDriveDiagnostics();

private:
  bool moveFootWithOffsets( RobotDog_Leg& leg, Vector3 const& target_local_pos_m, int leg_index );

  // Ramps every active leg from its current pose to config.startup_stand_foot_m, all legs together, then waits for every motor.
  bool moveAllLegsToStand();

  // init() itself; init() adds the end of the start-up's report (InitProgress::finished()).
  bool initRobot();
  void logDriveAngles( char const* when ); // UART only: every drive's own angle, addon and joint angle (STM32; nothing on the PC)

  // logDriveAnglesTable(): what every drive has shown since its first call (joint angles, deg).
  float angles_seen_min[LEGS_COUNT][3];
  float angles_seen_max[LEGS_COUNT][3];
  bool  angles_seen_any[LEGS_COUNT][3] = {};
  // trackDriveAngles() too: has the drive sent any encoder frame, and has any of them been other than exactly 0.0 / 0.0.
  bool  raw_seen_frame  [LEGS_COUNT][3] = {};
  bool  raw_seen_nonzero[LEGS_COUNT][3] = {};

  // The start-up's report: to the log and to init_progress. Legs by index (DogLegId), joints 0 abduction, 1 hip, 2 knee.
  void initShowAll();                                          // every drive as it is before the first stage
  void initStage( int number, char const* title );
  void initMotor( int leg, int joint, InitMotorState state ); // only a change goes out
  void initLegMotors( int leg, InitMotorState state );        // all three drives of the leg
  void initNote( char const* fmt, ... );                      // "Startup: ..." in the log, and the screen's note line
  // A failure: the drive (or the whole leg, joint < 0; or nothing in particular, leg < 0) is shown FAILED, the rest stops "working",
  // the cause goes to the log and the screen - and the fault is latched (fail()). Returns false, for "return initFailed( ... );".
  bool initFailed( int leg, int joint, char const* what );
#if defined(DOG_PLATFORM_STM32)
  bool initResetDrive( int leg, int joint );                  // clear errors + IDLE confirmed, one drive
  bool initLegFailed( int leg, char const* what );            // a staged LegActuatorsGim call failed: the drive it names (failedJoint())
#endif

  // Logs what failed and on which leg ("-" = not leg-specific) and latches the fault. Start-up and run time alike.
  // A robot that was up and running is first lowered to the floor (startFaultLanding()); anything else is disarmed at once.
  bool fail( char const* what, char const* leg_name );

  void stop();                           // latches is_stopped; releases the drives at once unless a landing is running
  bool startFaultLanding();              // false = nothing to lower or nobody to do it - disarm right away
  bool planFaultLanding( double time );  // the way down for the legs in fault_landing.follows[], from where they are commanded now
  void updateFaultLanding( Real dt );    // one control tick of it; ends with finishFault()
  void dropLandingLeg( int leg_index, char const* why );
  void finishFault();                    // every drive to IDLE, and the repeats until they confirm (serviceFault())

  // Mode switching (see requestMovingMode()).
  bool requestMode( RobotMovingMode mode, bool set_gait, DogGaitType gait_type );
  void beginGaitStop( double time );
  void updateGaitStop( double time );       // while pending: starts the transition at the right moment
  void startModeTransition( double time );  // the feet to the stand pose, from wherever they are commanded
  Real transitionProgress( double time ) const;
  bool updateModeTransition( double time );
  bool enterMode( RobotMovingMode mode, double time ); // the mode-specific start, from the stand pose
  bool startFootResettle( double time );   // false = not here (it has said why): the robot simply stays in the stand
  bool updateFootResettle( double time );  // false = the legs could not be commanded (the caller fails)
  void setResettlePhase( FootResettle::Phase phase, double time );
  void startResettleMove( Vector3 const& to_m, FootResettle::Phase phase, double time ); // the body to its next place (SHIFT / CENTRE), four feet down
  Vector3 resettleShift( int leg ) const;  // the shift for lifting this leg (the offset of every foot target)
  bool moveLegsToFootTargets( Vector3 const targets_m[LEGS_COUNT] ); // per-leg targets; all IK first, then all commands
  bool commandedFootPosition( RobotDog_Leg& leg, Vector3& out_local_m ); // FK of the last commanded pose
  Real gaitBlendIn( double time ) const; // 0 -> 1 after a runtime switch into the gait; 1 otherwise
  void correctStrideFade( Vector3 targets_m[LEGS_COUNT], double time );

  bool initSimpleJump();
  bool initSlowSquat();
  bool initStraightLegs();
  bool initLegCalibration();
  bool initZeroCalibration();

  // Splits the weight between the standing legs and hands every leg its share; fades in and out with the mode.
  void updateGravityFeedForward( Real dt, double time );

  // The split itself: level 0..1 of the full weight, weights[i] 0..1 - how much leg i may carry.
  void applyGravityFeedForward( Real level, Real const weights[LEGS_COUNT] );

  // How much of the weight leg may carry right now, 0..1: 1 standing, 0 in swing, a smooth ramp around touchdown and lift-off.
  Real legSupportWeight( DogLegId leg_id, double time ) const;

#if defined(DOG_PLATFORM_STM32)
  void sampleSquatCurrents();
#endif

  double myGlobalTime() const; // the controller's own time base, in seconds
  double dtSum() const; // sim time in seconds (sum of all dt's)
};
