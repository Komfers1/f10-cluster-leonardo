// SimHub > Settings > Plugins > Custom serial devices > message
// Enable "Use JavaScript". Recommended update rate: 60 Hz (30–60 Hz), using a newline terminator.
// Uses established SimHub properties for ETS2/ATS; fuel is always included.
function prop(name) {
  try {
    var v = $prop(name);
    return (v === null || typeof v === 'undefined') ? null : v;
  } catch (e) {
    return null;
  }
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

// These are the standard SimHub GameData property paths.
var speed = numberOr(prop('DataCorePlugin.GameData.SpeedKmh'), 0);
var rpm = numberOr(prop('DataCorePlugin.GameData.Rpms'), 0);
var gearRaw = prop('DataCorePlugin.GameData.Gear');
var gearText = String(gearRaw === null || typeof gearRaw === 'undefined' ? 'N' : gearRaw).toUpperCase();

var gear = 'D';
if (gearText === 'R' || gearText.indexOf('R') === 0 ||
    (isFinite(Number(gearText)) && Number(gearText) < 0)) {
  gear = 'R';
} else if (gearText === 'N' ||
           (isFinite(Number(gearText)) && Number(gearText) === 0)) {
  gear = 'N';
}

// Indicator switch states: both On = hazard. Active reflects the flashing phase.
var left = bool01(prop('DataCorePlugin.GameRawData.Lights.BlinkerLeftActive'));
var right = bool01(prop('DataCorePlugin.GameRawData.Lights.BlinkerRightActive'));
var leftOn = bool01(prop('DataCorePlugin.GameRawData.Lights.BlinkerLeftOn'));
var rightOn = bool01(prop('DataCorePlugin.GameRawData.Lights.BlinkerRightOn'));
var hazard = (leftOn && rightOn) ? 1 : 0;

var handbrake = bool01(prop('DataCorePlugin.GameData.Handbrake'));
if (!handbrake) handbrake = bool01(prop('DataCorePlugin.GameRawData.Drivetrain.ParkingBrake'));
var low = bool01(prop('DataCorePlugin.GameRawData.Lights.LowBeams'));
var parking = bool01(prop('DataCorePlugin.GameRawData.Lights.ParkingLights'));
var high = bool01(prop('DataCorePlugin.GameRawData.Lights.HighBeams'));
var paused = bool01(prop('DataCorePlugin.GamePaused'));
if (!paused) paused = bool01(prop('DataCorePlugin.GameRawData.Paused'));
var running = bool01(prop('DataCorePlugin.GameRunning'));

// FuelPercent is a 0..100 property. Fall back to Fuel / MaxFuel if unavailable.
var fuel = numberOr(prop('DataCorePlugin.GameData.FuelPercent'), -1);
if (fuel < 0 || fuel > 100) {
  var fuelAmount = numberOr(prop('DataCorePlugin.GameData.Fuel'), -1);
  var fuelMaximum = numberOr(prop('DataCorePlugin.GameData.MaxFuel'), -1);
  if (fuelAmount >= 0 && fuelMaximum > 0) {
    fuel = 100.0 * fuelAmount / fuelMaximum;
  }
}
// Always send the field so the Arduino Leonardo cannot silently retain a stale 50% value.
// 50 is only a safe fallback if SimHub exposes neither fuel property.
if (fuel < 0 || fuel > 100 || !isFinite(fuel)) fuel = 50;

// Clock source: the Windows local clock running SimHub.
// The Arduino Leonardo sends experimental CAN 0x39E frames from these values once per second.
var now = new Date();
var hours = now.getHours();
var minutes = now.getMinutes();

var msg = {
  action: 10,
  spe: Math.round(Math.max(0, Math.min(260, speed))),
  gea: gear,
  rpm: Math.round(Math.max(0, Math.min(6000, rpm))),
  fuel: Math.round(Math.max(0, Math.min(100, fuel))),
  lft: left,
  rit: right,
  haz: hazard,
  hnb: handbrake,
  low: low,
  par: parking,
  high: high,
  tra: 0,
  pau: paused,
  run: running,
  hh: hours,
  mm: minutes
};

return JSON.stringify(msg) + '\n';
