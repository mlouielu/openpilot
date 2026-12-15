using Cxx = import "/include/c++.capnp";
$Cxx.namespace("cereal");

@0xb526ba661d550a59;

# custom.capnp: a home for empty structs reserved for custom forks
# These structs are guaranteed to remain reserved and empty in mainline
# cereal, so use these if you want custom events in your fork.

# DO rename the structs
# DON'T change the identifier (e.g. @0x81c2f05a394cf4af)

struct BrakeLights @0x81c2f05a394cf4af {
  on @0 :Bool;  # brake lights, from the pedal or the car braking itself (e.g. stock ACC)
  pressure @1 :Float32;  # brake pressure in the car's raw units, 0 when unknown
}

struct StockAcc @0xaedffd8f31e7b55d {
  available @0 :Bool;  # whether the car reports its stock ACC command
  active @1 :Bool;  # stock ACC is engaged
  accelCmd @2 :Float32;  # m/s^2, what stock ACC is asking for
  leadDetected @3 :Bool;  # stock ACC sees a car ahead
  leadDistanceBars @4 :UInt8;  # how close it is: 0 none, 1 farthest to 5 nearest
  owner @5 :Owner;  # who controls speed on a car that switches between stock ACC and openpilot longitudinal
  followBars @6 :UInt8;  # openpilot longitudinal's distance bars there, 1 to 4
  slowHint @7 :SlowHint;  # the driver's hint to slow down, RES while openpilot drives
  slowHintLeft @8 :Float32;  # s of the glide left, 0 otherwise
  acceptanceProbe @9 :Bool;  # developer: the PCM counter/checksum acceptance probe is injecting on bus 0 (stopped, owned)
  acceptanceProbeArmed @10 :Bool;  # developer: the acceptance probe switch is on (may not be injecting yet)
  acceptanceVerdictCount @11 :UInt32;  # developer: acceptance-probe frames judged so far; bumps on each verdict
  acceptanceVerdictDipped @12 :Bool;  # developer: ACCEL_REQUEST dipped on the latest judged test (for a step, it was accepted)
  acceptanceVerdictTest @13 :UInt8;  # developer: its test, 1-based into the probe's TESTS (0: none yet)
  acceptanceVerdictName @14 :Text;  # developer: that test's name, e.g. "step-3" or "same dip1st 10ms"
  radarShadowArmed @15 :Bool;  # the switch is on: openpilot's acceleration may go out behind the live radar's frames
  radarShadow @16 :Bool;  # it does now: the stock radar is alive, its MRCC engaged, and openpilot sets the acceleration
  radarShadowPriority @17 :Bool;  # the radar is braking hard: its command goes out unless openpilot's brakes more
  radarShadowPcmShare @18 :Float32;  # of the PCM's last second of ACCEL_REQUEST, the part that followed openpilot's copy, 0 to 1; -1 when it can't be told (the two commands agree, or stopped)

  enum SlowHint {
    none @0;
    glide @1;  # RES: glide, no gas, for a stop the model can't see yet
    stop @2;  # RES twice quickly: brake to a stop, e.g. at a yellow light the model would drive through
  }

  enum Owner {
    stock @0;
    takingOver @1;  # asked for openpilot, waiting for stock cruise to end (or a stop, above the moving takeover speed)
    openpilot @2;  # the stock radar is silenced: openpilot controls speed and the radar's AEB is off
    handingBack @3;
    radarBooting @4;  # handed back: the stock radar restarts and doesn't take SET yet
  }
}

struct CustomReserved2 @0xf35cc4560bbf6ec2 {
}

struct MazdaFuel @0xda96579883444c35 {
  tripAvgMpg @0 :Float32;  # the cluster's trip A average (0x4f3 bytes 4-5), updated once a minute, 0 when it has none
  driveAvgMpg @1 :Float32;  # this drive's average, from the distance and fuel used counters (0x420), 0 for the first 0.1 mi
  peekCount @2 :UInt32;  # double presses of distance+ at 4 bars, which ask the UI to show the mpg for a few seconds
}

struct LongitudinalSource @0x80ae746ee2596b11 {
  source @0 :Source;  # which request set the planner's acceleration, and how
  modelAccel @1 :Float32;  # m/s^2, the model's request after the personality boost, before the set-speed pull
  pulledAccel @2 :Float32;  # the model's request after the set-speed pull
  cruiseAccel @3 :Float32;  # cruise's request before the glide
  glidedAccel @4 :Float32;  # cruise's request after the glide
  mpcAccel @5 :Float32;  # the following-distance MPC's request
  blended @6 :Bool;  # blended (the MPC and cruise drive, the model for slowdowns) in place of the set-speed pull
  planBrakeMode @7 :UInt8;  # the plan brake: 0 off, 1 gentle, 2 standard
  planBrakeAccel @8 :Float32;  # its cap at that mode (off: at standard, not applied), NaN for none
  planImpliedAccel @9 :Float32;  # the braking the model's plan implies over 6 or 10 s, NaN without a plan
  pathLatAccel @10 :Float32;  # the most sideways accel on the model's path: a planned slowdown for a bend or not
  longMode @11 :UInt8;  # how it's arbitrated: 0 the stack (pull or blend), 1 model-led (the model drives, the MPC a safety net)

  enum Source {
    model @0;
    pull @1;  # the model's request, raised by the set speed
    cruise @2;
    glide @3;  # cruise's request, softened over the set speed
    lead @4;  # the following-distance MPC, for a lead
    closing @5;  # the closing glide's cap, for a lead the car is closing in on at highway speed
    curve @6;  # the curve limit's cap, for a bend on the model's path ahead, e.g. an exit ramp
    plan @7;  # the plan brake's cap, for a stop or slowdown the model's plan shows ahead
    stop @8;  # the final stop's cap, braking on through the last of a stop to the hold
    hint @9;  # the driver's slow hint, a glide or a stop asked for with RES
    net @10;  # model-led: the safety net, the MPC's braking for a lead limited to the kinematic need
  }
}

struct CustomReserved5 @0xa5cd762cd951a455 {
}

struct CustomReserved6 @0xf98d843bfd7004a3 {
}

struct CustomReserved7 @0xb86e6369214c01c8 {
}

struct CustomReserved8 @0xf416ec09499d9d19 {
}

struct CustomReserved9 @0xa1680744031fdb2d {
}

struct CustomReserved10 @0xcb9fd56c7057593a {
}

struct CustomReserved11 @0xc2243c65e0340384 {
}

struct CustomReserved12 @0x9ccdc8676701b412 {
}

struct CustomReserved13 @0xcd96dafb67a082d0 {
}

struct CustomReserved14 @0xb057204d7deadf3f {
}

struct CustomReserved15 @0xbd443b539493bc68 {
}

struct CustomReserved16 @0xfc6241ed8877b611 {
}

struct CustomReserved17 @0xa30662f84033036c {
}

struct CustomReserved18 @0xc86a3d38d13eb3ef {
}

struct CustomReserved19 @0xa4f1eb3323f5f582 {
}
