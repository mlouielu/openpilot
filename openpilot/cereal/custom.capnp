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
}

struct MazdaDebug @0xf35cc4560bbf6ec2 {
  # Mazda CAN fields under investigation, for the debug overlay. Not used for control.
  gear @0 :Int8;  # GEAR.GEAR_BOX: 1-6 in D, 0 P, 14 R, 15 shifting, -1 unknown
  rpm @1 :Float32;
  fuelLeftL @2 :Float32;  # 0x4f6 byte2 x 0.25 L, -1 unknown
  fuelCounter @3 :Int32;  # 0x420 byte2, fuel used, ~0.2 mL per count, wraps at 256, -1 unknown
  rangeRaw @4 :Data;  # 0x3d1, the whole frame, see rangeMi
  tankRaw @5 :Int32;  # 0x43d bytes 2-3, raw tank sender?, -1 unknown
  radarTracks @6 :List(RadarTrack);  # 0x361-0x364, occupied slots only
  loadFd @7 :Int32;  # 0xfd intel 41|14, engine load: floor while coasting in fuel cut, -1 unknown
  load167 @8 :Int16;  # 0x167 motorola 38|6, a coarser engine load, -1 unknown
  distanceCounter @9 :Int16;  # 0x420 byte1, distance, ~0.2 m per count, wraps at 256, -1 unknown
  rangeMi @11 :Int16;  # 0x3d1 intel 50|9, distance to empty in miles (falls 1 per mile driven), -1 unknown
  tripAvgRaw @10 :Int32;  # 0x4f3 bytes 4-5, trip A's average in 0.01 L/100km, once a minute, 0xfffe no data, -1 unknown

  struct RadarTrack {
    slot @0 :UInt8;  # 0-3 for 0x361-0x364
    dist @1 :Float32;  # m from the radar
    angle @2 :Float32;  # deg, sign unverified
    vRel @3 :Float32;  # m/s, track speed minus ours
  }
}

struct CustomReserved3 @0xda96579883444c35 {
}

struct CustomReserved4 @0x80ae746ee2596b11 {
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
