// SimHub > Settings > Plugins > Custom serial devices > message
// Enable "Use JavaScript". Recommended update rate: 60 Hz (30-60 Hz), newline terminator.
// Works with ETS2 / ATS (SCS SDK raw data + SimHub GameData fallback) and
// still sends the fields used by Forza Horizon via SimHub GameData.
function prop(name) {
  try {
    var v = $prop(name);
    return (v === null || typeof v === 'undefined') ? null : v;
  } catch (e) {
    return null;
  }
}

function propAny(names) {
  for (var i = 0; i < names.length; i++) {
    var v = prop(names[i]);
    if (v !== null && typeof v !== 'undefined' && v !== '') return v;
  }
  return null;
}

function numberOr(v, fallback) {
  if (v === null || typeof v === 'undefined' || v === '') return fallback;
  var n = Number(v);
  return isFinite(n) ? n : fallback;
}

function bool01(v) {
  if (v === true) return 1;
  if (v === false || v === null || typeof v === 'undefined' || v === '') return 0;
  var s = String(v).toLowerCase();
  if (s === 'true') return 1;
  if (s === 'false') return 0;
  var n = Number(v);
  return isFinite(n) && n !== 0 ? 1 : 0;
}

var RAW = 'DataCorePlugin.GameRawData.';
var TRUCK = RAW + 'TruckValues.CurrentValues.';
var DASH = TRUCK + 'DashboardValues.';
var LIGHTS = TRUCK + 'LightsValues.';
var BRAKES = TRUCK + 'MotorValues.BrakeValues.';
var WARN = DASH + 'WarningValues.';

// Speed and RPM
var speed = numberOr(propAny([
  'DataCorePlugin.GameData.SpeedKmh',
  DASH + 'Speed.Kph'
]), 0);
var rpm = numberOr(propAny([
  'DataCorePlugin.GameData.Rpms',
  DASH + 'RPM'
]), 0);

// Gear letter + forward gear index + mode (D / S / M).
// Manual gearbox detection: ETS2 shifter type 3 = Manual, 4 = H-Shifter
// (DataCorePlugin.GameRawData.TruckValues.ConstantsValues.MotorValues.ShifterTypeValue;
// legacy ETS2 path: DataCorePlugin.GameRawData.Drivetrain.ShifterType string).
// Set FORCE_MANUAL_GEARBOX = true to always show forward gears as M1..M8
// (for BeamNG.drive / Forza / other games with manual gearbox).
var FORCE_MANUAL_GEARBOX = false;
var manualGearbox = FORCE_MANUAL_GEARBOX;
var shifterRaw = propAny([
  RAW + 'TruckValues.ConstantsValues.MotorValues.ShifterTypeValue',
  RAW + 'Drivetrain.ShifterType'
]);
if (typeof shifterRaw === 'string') {
  var shifterText = shifterRaw.toLowerCase();
  if (shifterText.indexOf('manual') >= 0 || shifterText.indexOf('hshift') >= 0) manualGearbox = true;
} else {
  var shifterNum = numberOr(shifterRaw, -1);
  if (shifterNum === 3 || shifterNum === 4) manualGearbox = true;
}

var gearRaw = prop('DataCorePlugin.GameData.Gear');
var gearText = String(gearRaw === null || typeof gearRaw === 'undefined' ? 'N' : gearRaw).toUpperCase();
var gearLetter = 'D';
var gearIndex = 0;
var gearMode = manualGearbox ? 'M' : 'D';
var numMatch = gearText.match(/-?[0-9]+/);
var gearNum = numMatch ? parseInt(numMatch[0], 10) : NaN;

if (gearText === 'P' || gearText.indexOf('P') === 0) {
  gearLetter = 'P';
} else if (gearText === 'R' || gearText.indexOf('R') === 0 ||
           (isFinite(gearNum) && gearNum < 0)) {
  gearLetter = 'R';
} else if (gearText === 'N' || (isFinite(gearNum) && gearNum === 0)) {
  gearLetter = 'N';
} else {
  if (gearText.indexOf('S') === 0) gearMode = 'S';
  else if (gearText.indexOf('M') === 0) gearMode = 'M';
  gearLetter = gearMode;
  if (isFinite(gearNum) && gearNum > 0) {
    gearIndex = Math.min(8, Math.round(gearNum));
  }
}

// Fallback: if generic Gear had no digit (e.g. "D", "M", empty), use the ETS2
// selected gear index (-1 = R, 0 = N, 1.. = forward).
if (gearLetter !== 'P' && gearLetter !== 'R' && gearLetter !== 'N' && gearIndex === 0) {
  var selectedGear = numberOr(prop(TRUCK + 'MotorValues.GearValues.Selected'), 0);
  if (selectedGear < 0) {
    gearLetter = 'R';
  } else if (selectedGear > 0) {
    gearIndex = Math.min(8, Math.round(selectedGear));
  }
}

// BeamNG OutGauge dash-lights bitmask (also used as fallback for other OutGauge games):
// bit1 (2) = full beam, bit2 (4) = handbrake, bit5 (32) = left signal, bit6 (64) = right signal.
var showLights = numberOr(propAny([
  'DataCorePlugin.GameRawData.ShowLights',
  'GameRawData.ShowLights'
]), 0);

// Steering indicators: both switches On = hazard. Active reflects the flashing phase.
// Generic SimHub properties (TurnIndicatorLeft/Right) work in BeamNG.drive, ETS2 and other games.
var left = bool01(propAny([RAW + 'Lights.BlinkerLeftActive', LIGHTS + 'BlinkerLeftActive', RAW + 'light_Signal_L', 'DataCorePlugin.GameData.TurnIndicatorLeft']));
var right = bool01(propAny([RAW + 'Lights.BlinkerRightActive', LIGHTS + 'BlinkerRightActive', RAW + 'light_Signal_R', 'DataCorePlugin.GameData.TurnIndicatorRight']));
var leftOn = bool01(propAny([RAW + 'Lights.BlinkerLeftOn', LIGHTS + 'BlinkerLeftOn', RAW + 'light_Signal_L', 'DataCorePlugin.GameData.TurnIndicatorLeft']));
var rightOn = bool01(propAny([RAW + 'Lights.BlinkerRightOn', LIGHTS + 'BlinkerRightOn', RAW + 'light_Signal_R', 'DataCorePlugin.GameData.TurnIndicatorRight']));
if (showLights & 32) { left = 1; leftOn = 1; }
if (showLights & 64) { right = 1; rightOn = 1; }
var hazardSwitch = bool01(propAny([LIGHTS + 'HazardWarningLights', RAW + 'Lights.HazardWarningLights', RAW + 'light_HazardEnabled']));
var hazard = ((leftOn && rightOn) || hazardSwitch) ? 1 : 0;

// Handbrake
var handbrake = bool01(propAny([
  'DataCorePlugin.GameData.Handbrake',
  RAW + 'Drivetrain.ParkingBrake',
  BRAKES + 'ParkingBrake',
  RAW + 'light_Parkingbrake'
]));
if (!handbrake && (showLights & 4)) handbrake = 1;

// Lights
// BeamNG: low beam / fog / tire deflation come from the SH Telemetry Mod
// (DataCorePlugin.GameRawData.light_LowBeam, light_Fog, wheel_isDeflated_*).
var low = bool01(propAny([RAW + 'Lights.LowBeams', LIGHTS + 'BeamLow', RAW + 'light_LowBeam']));
if (!low && bool01(prop(RAW + 'light_LowHighBeam'))) low = 1;
var parking = bool01(propAny([RAW + 'Lights.ParkingLights', LIGHTS + 'Parking', RAW + 'light_Parking']));
var high = bool01(propAny([RAW + 'Lights.HighBeams', LIGHTS + 'BeamHigh', RAW + 'light_HighBeam']));
if (!high && (showLights & 2)) high = 1;
var frontFog = bool01(propAny([LIGHTS + 'AuxFront', RAW + 'Lights.FrontAux', RAW + 'light_Fog']));
var beacon = bool01(propAny([LIGHTS + 'Beacon', RAW + 'Lights.Beacon']));
if (!frontFog && beacon) frontFog = 1;

// TPMS per-wheel warnings (BeamNG SH Telemetry Mod): bit0 FL, bit1 FR, bit2 RL, bit3 RR
var tireMask = 0;
if (bool01(prop(RAW + 'wheel_isDeflated_fl'))) tireMask |= 1;
if (bool01(prop(RAW + 'wheel_isDeflated_fr'))) tireMask |= 2;
if (bool01(prop(RAW + 'wheel_isDeflated_rl'))) tireMask |= 4;
if (bool01(prop(RAW + 'wheel_isDeflated_rr'))) tireMask |= 8;

// Backlight brightness (0..100). ETS2 returns 0..1; keep full brightness if missing/zero.
var backlightRaw = numberOr(prop(LIGHTS + 'DashboardBacklight'), -1);
var brightness = 100;
if (backlightRaw > 0.05) {
  brightness = backlightRaw <= 1.0 ? Math.round(backlightRaw * 100) : Math.round(backlightRaw);
  brightness = Math.max(0, Math.min(100, brightness));
}

// Game state
var paused = bool01(prop('DataCorePlugin.GamePaused'));
if (!paused) paused = bool01(propAny([RAW + 'Paused', DASH + 'Paused']));
var running = bool01(prop('DataCorePlugin.GameRunning'));
if (!running) running = bool01(propAny([DASH + 'EngineEnabled', TRUCK + 'EngineEnabled']));
if (!running && rpm > 50) running = 1;

// Fuel 0..100 %
var fuel = numberOr(propAny(['DataCorePlugin.GameData.FuelPercent', 'DataCorePlugin.GameData.FuelPercentRemaining']), -1);
if (fuel < 0 || fuel > 100) {
  var fuelAmount = numberOr(prop('DataCorePlugin.GameData.Fuel'), -1);
  var fuelMaximum = numberOr(prop('DataCorePlugin.GameData.MaxFuel'), -1);
  if (fuelAmount >= 0 && fuelMaximum > 0) {
    fuel = 100.0 * fuelAmount / fuelMaximum;
  }
}
if (fuel < 0 || fuel > 100 || !isFinite(fuel)) {
  var rawFuel = numberOr(prop(DASH + 'FuelValue.Amount'), -1);
  var rawCapacity = numberOr(prop(RAW + 'TruckValues.ConstantsValues.CapacityValues.Fuel'), -1);
  if (rawFuel >= 0 && rawCapacity > 0) fuel = 100.0 * rawFuel / rawCapacity;
}
if (fuel < 0 || fuel > 100 || !isFinite(fuel)) fuel = 50;

// Temperatures: ETS2 truck telemetry, BeamNG SH Telemetry Mod, or generic SimHub values
var waterT = numberOr(propAny([
  DASH + 'WaterTemperature',
  RAW + 'waterTemp',
  'DataCorePlugin.GameData.WaterTemperature'
]), -999);
if (waterT < -50 || waterT > 250) waterT = 90;
var oilT = numberOr(propAny([
  DASH + 'OilTemperature',
  RAW + 'oilTemp',
  'DataCorePlugin.GameData.OilTemperature'
]), -999);
if (oilT < -50 || oilT > 250) oilT = waterT;
waterT = Math.round(Math.max(50, Math.min(150, waterT)));
oilT = Math.round(Math.max(0, Math.min(200, oilT)));

// Outside temperature (not available in ETS2 -> 20 C fallback)
var outsideT = numberOr(propAny([
  'DataCorePlugin.GameData.AirTemperature',
  'DataCorePlugin.GameData.AmbientTemperature'
]), 20);
if (outsideT < -40 || outsideT > 87) outsideT = 20;
outsideT = Math.round(outsideT);

// ETS2 damage indicators (SCS truck interior documentation):
//   indicator_warning (yellow check / damage warning) -> damage >= 15 %
//   indicator_stop    (red check / critical damage)   -> damage >= 50 %
// Game uses the worst damaged truck part (engine, gearbox, cabin, chassis, wheels).
var damageEngine = numberOr(prop(TRUCK + 'DamageValues.Engine'), 0);
var damageGearbox = numberOr(prop(TRUCK + 'DamageValues.Transmission'), 0);
var damageCabin = numberOr(prop(TRUCK + 'DamageValues.Cabin'), 0);
var damageChassis = numberOr(prop(TRUCK + 'DamageValues.Chassis'), 0);
var damageWheels = numberOr(prop(TRUCK + 'DamageValues.WheelsAvg'), 0);
var maxTruckDamage = Math.max(damageEngine, damageGearbox, damageCabin, damageChassis, damageWheels);
var checkEngine = maxTruckDamage >= 0.15 ? 1 : 0;
var criticalDamage = maxTruckDamage >= 0.50 ? 1 : 0;

// Speed limit for the overspeed warning (CC-ID 62), km/h.
// Uses the road speed limit from ETS2 when available, otherwise 80 km/h.
var DEFAULT_SPEED_LIMIT_KMH = 80;
var speedLimitRaw = numberOr(propAny([
  'DataCorePlugin.GameRawData.NavigationValues.SpeedLimit.Kph',
  'DataCorePlugin.GameRawData.Job.SpeedLimitKmh',
  'DataCorePlugin.GameData.SpeedLimit'
]), 0);
var speedLimit = (speedLimitRaw > 5 && speedLimitRaw <= 200) ? Math.round(speedLimitRaw) : DEFAULT_SPEED_LIMIT_KMH;

// Cruise control enabled
var cruise = bool01(propAny([
  'DataCorePlugin.GameRawData.TruckValues.CurrentValues.DashboardValues.CruiseControl',
  'DataCorePlugin.GameRawData.Drivetrain.CruiseControl',
  'DataCorePlugin.GameData.CruiseControl'
]));

// Trailer attached
var trailerAttached = bool01(propAny([
  'DataCorePlugin.GameRawData.Job.TrailerAttached',
  'DataCorePlugin.GameRawData.TrailerAttached',
  'DataCorePlugin.GameData.TrailerAttached',
  'DataCorePlugin.GameRawData.TruckValues.CurrentValues.TrailerAttached'
]));

// Clock source: the Windows local clock running SimHub.
var now = new Date();
var hours = now.getHours();
var minutes = now.getMinutes();

var msg = {
  action: 10,
  spe: Math.round(Math.max(0, Math.min(260, speed))),
  gea: gearLetter,
  gix: gearIndex,
  rpm: Math.round(Math.max(0, Math.min(6000, rpm))),
  fuel: Math.round(Math.max(0, Math.min(100, fuel))),
  ct: waterT,
  ot: oilT,
  oat: outsideT,
  brt: brightness,
  drm: 2,
  lft: left,
  rit: right,
  haz: hazard,
  hnb: handbrake,
  low: low,
  par: parking,
  high: high,
  fogf: frontFog,
  fogr: 0,
  tra: 0,
  cel: checkEngine,
  celr: criticalDamage,
  lim: speedLimit,
  cru: cruise,
  trl: trailerAttached,
  dor: 0,
  tir: tireMask,
  pau: paused,
  run: running,
  hh: hours,
  mm: minutes
};

return JSON.stringify(msg) + '\n';
