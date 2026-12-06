// R3: shared level-based staged drain PWM for methods 1/2/3.
// BOOT DEFAULTS: o 1 (STAGED), h 40 (fixed 40-second method-3 prediction).
// Rising: PWM173 -> PWM204 at h>=4.0cm -> PWM255 at h>=4.3cm.
// Falling: PWM255 -> PWM204 at h<=4.0cm -> PWM173 at h<=3.7cm.
// Any active drain stops at h<=2.3cm; a large fall may skip an intermediate stage.
// o 0 restores fixed PWM173 for comparison. o/h settings are RAM-only.
// Existing EEPROM calibration, sensor filter and scenario profiles are retained.
// This output policy is an experimental candidate, not a validated performance gain.
// After upload: p, o 1, h 40; restore actual depth to 2.3cm; run 2 3 / run 3 3.
// Manual a/b and timed s/d remain timer/PWM commands, outside the staged policy.
// Calibration ceiling 7.2cm is NOT the automatic trial stop (5.7cm).
#include <Arduino.h>
#include <EEPROM.h>
#include <math.h>
#include <stdlib.h>
#include <ctype.h>
#include <string.h>

// PUMP_CONTROL_METHODS123 / Arduino Mega 2560 / Serial 115200, Newline
// run <method 1|2|3> <scenario 1|2|3>: independent inflow B + automatic drain A.
// Method 1: ON >=4.2cm; method 2: ON >=3.2cm; all methods OFF <=2.3cm.
// Method 3: fit a line to the latest ~10s of measured level while drain is OFF.
// predicted_h = current filtered h + selected horizon * positive fitted slope.
// Predicted h>=4.2cm for 0.5s starts the drain; actual estimate>=4.2cm also starts it.
// Once ON, stay ON until h<=2.3cm. Do not switch OFF just because slope falls.
// Fresh prediction history is required after drain OFF; no prediction during drain ON.
// 10s window, >=9.5s coverage and >=90 samples; >300ms gaps/invalid samples reset it.
// The small coverage tolerance allows real sampling jitter. LOW_SENS disables prediction.
// Prediction assumes the recent rise continues; no future inflow schedule is used.
// This is trend-based anticipatory ON/OFF control, not optimization-based MPC.
// Prediction CSV fields include slope, predicted_cm, status, pred_horizon_s and pred_mode.
// DRAIN_ON event lines record the trigger and prediction BEFORE history is reset.
// Drain policy is common to all methods: fixed173 or staged173/204/255. Start depth=2.3cm.
// Five seconds of pumps-OFF preparation precede scenario time 0.
// Scenario 1: B=102 for 300s, then OFF.
// Scenario 2: B=153 for 240s, then OFF.
// Scenario 3: B=102 [0,60), 204 [60,90), 255 [90,270), 102 [270,330), OFF.
// After inflow ends, an already-running drain continues to 2.3cm, then DONE.
// Hazard metric: estimated h>4.7cm. Upper stop: estimated h>=5.7cm.
// Sensor loss/stale data for 1s, total 600s, or x -> abort BOTH pumps.
// LOW_SENS disables derivative only, not valid level-based control.
// CSV time_s is negative during preparation and starts at 0 for the scenario.
// q pauses rows ONLY; summary metrics continue. j prints the trial summary.
// Trial ends/aborts with a summary and paused rows; m resumes monitoring.
// Source: user-supplied inflow/control comparison plan dated 2026-11-05.
// Hardware docs: https://learn.adafruit.com/adafruit-drv8833-dc-stepper-motor-driver-breakout-board/pinouts
// Both pumps may operate together. SLP stays HIGH while either channel is ON.
// Firmware cannot detect an empty supply tank or a physically stalled pump.
// Sensor upper cutoff is not an independent physical overflow switch.
// Disconnect ALL power before changing wires. Remove the ESP32 connections.
// Mega: laptop USB-B power. Leave barrel jack, VIN and AREF unconnected.
// SEN030004: existing verified 5V VCC, GND=Mega GND, OUT=A0.
// Calibration update: measured water depth (cm) -> Mega ADC counts, sensor VCC=5V.
// DRV8833: AIN1=D5, AIN2=D6, BIN1=D9, BIN2=D10, SLP=D7.
// AOUT1/2=drain pump, BOUT1/2=fill pump. Keep existing working pump polarity.
// DRV8833 green Vmotor + / - = verified external 5V / GND, NEVER 12V.
// Connect external GND to Mega GND, with sensor GND returning directly to Mega.
// Do NOT connect external +5V to Mega 5V or 3.3V while USB-powered.
// Do NOT power pumps from the Mega. FLT/ASEN/BSEN remain unused.
//
// ADC is 10-bit (0..1023), reference=DEFAULT (Mega's nominal 5V supply).
// The displayed supply configuration is a label, NOT a voltage measurement.
// R2 raised sensor: calibration command range 2.2..7.2cm, up to 8 points.
// Existing valid tables within this range are retained; verify sensor position!
// Missing/invalid tables start empty. No invented ADC profile is installed.
// c <actual depth cm>: capture 10s of still water with pumps OFF, save to EEPROM.
// Depth is measured from the tank bottom, NOT the printed sensor ruler.
// Clear old-position data with z; never clear valid new-position data unnecessarily.
// EEPROM bytes 0..sizeof(CalibrationTable)-1 reserved for this sketch.
// Firmware version magic prevents unrelated EEPROM data loading as calibration.
//
// s 30: FILL 5s OFF -> 30s ON -> 15s OFF. d 30: DRAIN, same schedule.
// a 5 / b 5: immediate drain/fill, max 30s. Optional PWM 1..255.
// Legacy s/d/a/b are TIME-LIMITED only. The new run command adds level control and fault stops.
// Watch actual water; keep pump intake submerged. x=STOP immediately on receipt.
// Start with a 2 / b 2 to check pump identity before longer trials.
// q pauses CSV only, sensing/timing continue; r resumes. No paused rows saved.
// v 1.3 2.35: independent ruler start/end for LAST actual pump operation.
// m: pumps OFF and monitor. p: calibration. z: clear. f: disabled (no old-position profile). ?: help.
//
// Filter V2: 9-read burst median -> 3-sample median -> adaptive EMA.
// At 100 ms sampling: tau=0.15 s for small changes (alpha=0.4),
// tau=0.05 s when the median differs by >=3 ADC (alpha~0.667).
// This smooths integer ADC jitter; it does NOT correct drift/calibration bias.
// Median delay is about 0.1 s on a ramp; EMA adds ~0.15 s at slow changes.
// EMA depends ONLY on measured ADC/time, never pump PWM or assumed flow.
// Filter, manual pump commands and timers retained; EEPROM profile version is unchanged.
// CSV retains the R2 columns and appends drain_policy and drain_stage (0=OFF,1=173,2=204,3=255).
// Rates: least-squares fit over ~3s; never derive a measurement from pump PWM.
// 3 ADC-count edge tolerance reports EDGE_EST, no rate or clamped fake level.
// LOW_SENS (<40 ADC/cm): estimate shown but cm/s withheld. Threshold is a
// practical quality gate, NOT a guaranteed sensor accuracy specification.
// Saturation/noise/hysteresis in the sensor cannot be repaired by filtering.
// Mega analogWrite PWM is 0..255; 255 is continuously ON, not 10-bit ADC units.
// Default PWM frequency differs from ESP32; remeasure flow at partial duty.

#if !defined(ARDUINO_AVR_MEGA2560) && !defined(UNIT_TEST)
#error "Select Arduino Mega or Mega 2560 (ATmega2560) in Tools > Board."
#endif

const int SENSOR_PIN=A0;
const int AIN1=5, AIN2=6, BIN1=9, BIN2=10, SLP=7;
const uint32_t SAMPLE_MS=100, BEFORE_MS=5000, AFTER_MS=15000;
const float TANK_AREA_CM2=540.0f; // approximate INNER horizontal area; change if measured
const int MAX_POINTS=8, CAL_SAMPLES=100, RATE_SAMPLES=31;
const float MIN_ADC_SEPARATION=5.0f, MIN_RATE_SENSITIVITY=40.0f;
const float MAX_CAL_SPREAD=8.0f, MAX_CAL_DRIFT=4.0f;
const float CAL_MIN_CM=2.2f, CAL_MAX_CM=7.2f;
const float EDGE_ADC_MARGIN=3.0f;
const int ADC_RAIL=1020;
const float FILTER_TAU_S=0.15f, FILTER_FAST_TAU_S=0.05f;
const float FILTER_FAST_DELTA_ADC=3.0f;
const uint32_t FILTER_MAX_GAP_MS=300;
const uint32_t CAL_MAGIC=0x4D454702; // retain EEPROM layout; range validation rejects incompatible tables
const float RATE_SENS_EPSILON=0.0001f; // floating-point tolerance at exactly 40 ADC/cm
const int MONITOR=0, BEFORE=1, RUN=2, AFTER=3, MANUAL=4, CALIBRATE=5;
const int TRIAL_PREP=6, TRIAL_RUN=7, TRIAL_TAIL=8;
const int DRAIN_PWM=173; // common base duty: approximately 68%
const int DRAIN_MID_PWM=204, DRAIN_HIGH_PWM=255;
const float BOOST_UP_CM=4.0f, FULL_UP_CM=4.3f;
const float FULL_DOWN_CM=4.0f, BOOST_DOWN_CM=3.7f;
const int OUTPUT_FIXED=0, OUTPUT_STAGED=1;
int drainOutputMode=OUTPUT_STAGED; // o 0=fixed, o 1=staged; RAM-only
const char *drainPolicyName(int mode) {return mode==OUTPUT_STAGED?"STAGED":"FIXED173";}
int drainStageForPwm(int pwm) {
  return pwm==0?0:pwm==DRAIN_PWM?1:pwm==DRAIN_MID_PWM?2:pwm==DRAIN_HIGH_PWM?3:-1;
}
// Called only for an already-enabled drain and a valid measured level.
// There is no inflow-scenario/time lookup here; PWM depends on level and prior PWM only.
int selectedDrainPwm(float level,int previousPwm,int policy) {
  if(!isfinite(level))return previousPwm;
  if(policy==OUTPUT_FIXED)return DRAIN_PWM;
  if(level>=FULL_UP_CM)return DRAIN_HIGH_PWM;
  if(previousPwm==DRAIN_HIGH_PWM && level>FULL_DOWN_CM)return DRAIN_HIGH_PWM;
  if(level>=BOOST_UP_CM)return DRAIN_MID_PWM;
  if(previousPwm>=DRAIN_MID_PWM && level>BOOST_DOWN_CM)return DRAIN_MID_PWM;
  return DRAIN_PWM;
}
void printOutputConfig() {
  Serial.print(F("# OUTPUT_CONFIG: mode="));Serial.print(drainPolicyName(drainOutputMode));
  Serial.print(F("; base_pwm="));Serial.print(DRAIN_PWM);
  Serial.print(F("; mid_pwm="));Serial.print(DRAIN_MID_PWM);
  Serial.print(F("; high_pwm="));Serial.print(DRAIN_HIGH_PWM);
  Serial.print(F("; mid_up_cm="));Serial.print(BOOST_UP_CM,3);
  Serial.print(F("; high_up_cm="));Serial.print(FULL_UP_CM,3);
  Serial.print(F("; high_down_cm="));Serial.print(FULL_DOWN_CM,3);
  Serial.print(F("; mid_down_cm="));Serial.print(BOOST_DOWN_CM,3);
  Serial.println(F("; all_methods_same_policy; automatic_run_only; RAM_ONLY; reset returns to o 1"));
}
const float START_LEVEL_CM=2.3f, DRAIN_OFF_CM=2.3f;
const float BASIC_ON_CM=4.2f, EARLY_ON_CM=3.2f;
const float DANGER_CM=4.7f, UPPER_STOP_CM=5.7f;
const float START_TOLERANCE_CM=0.25f, START_SPREAD_CM=0.30f;
const uint32_t TRIAL_PREP_MS=5000, TRIAL_MAX_MS=600000, SENSOR_LOSS_MS=1000;
const int PRED_SAMPLES=101, PRED_MIN_SAMPLES=90;
const uint32_t PRED_WINDOW_MS=10000, PRED_MIN_SPAN_MS=9500, PRED_CONFIRM_MS=500;
// Runtime selection: h 20 / h 40 / h 0 (adaptive). Reset defaults to fixed 40s.
// Only the prediction horizon changes. No future inflow/PWM schedule is consulted.
int horizonMode=40;
const float HORIZON_MIN_S=20.0f, HORIZON_MAX_S=40.0f;
float activeHorizonS=NAN;
const char *horizonModeName() {
  return horizonMode==0 ? "ADAPTIVE_LEVEL" : "FIXED";
}
float horizonForLevel(float level) {
  if(horizonMode!=0)return (float)horizonMode;
  float fraction=(level-DRAIN_OFF_CM)/(BASIC_ON_CM-DRAIN_OFF_CM);
  if(fraction<0)fraction=0;
  if(fraction>1)fraction=1;
  return HORIZON_MIN_S+(HORIZON_MAX_S-HORIZON_MIN_S)*fraction;
}
void printPredictionConfig() {
  Serial.print(F("# PRED_CONFIG: mode="));Serial.print(horizonModeName());
  Serial.print(F("; fixed_seconds="));Serial.print(horizonMode);
  Serial.print(F("; adaptive_min_s="));Serial.print(HORIZON_MIN_S,1);
  Serial.print(F("; adaptive_max_s="));Serial.print(HORIZON_MAX_S,1);
  Serial.print(F("; lower_level_cm="));Serial.print(DRAIN_OFF_CM,3);
  Serial.print(F("; upper_level_cm="));Serial.print(BASIC_ON_CM,3);
  Serial.println(F("; RAM_ONLY; reset returns to h 40; calibration unchanged"));
}
float predLevels[PRED_SAMPLES], predSlope=NAN, predictedLevel=NAN;
uint32_t predTimes[PRED_SAMPLES], predConfirmSince=0;
int predCount=0;
bool predReady=false, predConfirmActive=false;
const char *predictionStatus="WAIT_10S";
const int PREP_SAMPLES=20; // last 2 seconds of 10Hz measurements
int outputA=0, outputB=0;
struct TrialRecord {
  bool exists, started, finished, aborted;
  int method, scenario, outputPolicy, predictionMode;
  uint32_t id, prepMs, startMs, endMs, drainOnMs, drainRunMs, drainStarts;
  uint32_t lastGoodMs, previousSampleMs, missingMs, pausedRows;
  uint32_t pwmAccountMs, baseRunMs, midRunMs, highRunMs, pwmChanges;
  bool previousValid;
  float previousLevel, startLevel, endLevel, maxLevel, firstOnS, dangerMs;
  const char *reason;
};
TrialRecord experiment={};
float prepLevels[PREP_SAMPLES];
int prepCount=0, prepIndex=0;
bool trialMode();
void finishTrial(const char *reason,bool aborted);
void serviceTrialTiming();
void observeTrial(uint32_t at,float burst);
void printTrialSummary();
void startTrial(int method,int scenario);
void writePumpOutputs(int a,int b);

struct CalibrationTable {
  uint32_t magic, count;
  float cm[MAX_POINTS], adc[MAX_POINTS];
};
CalibrationTable cal;
bool storageReady=false, readyA=false, readyB=false, dataOutputEnabled=true;
int phase=MONITOR, activePWM=0, plannedPWM=255;
char activeChannel='-', stepChannel='B';
uint32_t logStartMs=0, lastSampleMs=0, phaseStartMs=0, pumpOnMs=0, runLimitMs=0;
uint32_t lastRunMs=0, trialId=0;
char lastRunChannel='-';
int lastRunPWM=0;
bool lastRunValid=false;
float windowAdc[3], latestAdc=NAN, latestLevel=NAN;
float smoothedAdc=NAN, latestMedianAdc=NAN;
uint32_t smoothTimeMs=0;
bool haveSmoothTime=false;
const char *filterMode="WARMUP";
int windowCount=0, windowIndex=0;
float rateAdc[RATE_SAMPLES], rateLevel[RATE_SAMPLES];
bool rateUsable[RATE_SAMPLES];
uint32_t rateMs[RATE_SAMPLES];
int rateCount=0;
float slopeAdc=NAN, slopeLevel=NAN;
float calSamples[CAL_SAMPLES], calTargetCm=0;
int calCount=0;
char lineBuffer[80];
int lineLength=0;
bool discardLine=false;

void printNumber(float x) {
  if (isfinite(x)) Serial.print(x,3); else Serial.print(F("nan"));
}
float median(float *v,int n) {
  if (n<1) return NAN;
  for(int i=1;i<n;i++){float x=v[i];int j=i-1;while(j>=0 && v[j]>x){v[j+1]=v[j];--j;}v[j+1]=x;}
  return n%2 ? v[n/2] : (v[n/2-1]+v[n/2])*0.5f;
}
float medianCopy(const float *v,int n) {
  float copy[CAL_SAMPLES];
  if(n<1 || n>CAL_SAMPLES) return NAN;
  memcpy(copy,v,n*sizeof(float)); return median(copy,n);
}
bool trialMode() {return phase==TRIAL_PREP || phase==TRIAL_RUN || phase==TRIAL_TAIL;}
const char *phaseName() {
  if(phase==TRIAL_PREP)return "PREPARE";
  if(phase==TRIAL_RUN)return "SCENARIO";
  if(phase==TRIAL_TAIL)return "DRAIN_TAIL";
  if(phase==BEFORE)return "BEFORE";
  if(phase==RUN)return stepChannel=='A'?"DRAIN_STEP":"FILL_STEP";
  if(phase==AFTER)return "AFTER";
  if(phase==MANUAL)return activeChannel=='A'?"MANUAL_A":"MANUAL_B";
  if(phase==CALIBRATE)return "CALIBRATE";
  return "MONITOR";
}
void resetPrediction(const char *status) {
  predCount=0;predReady=false;predSlope=predictedLevel=activeHorizonS=NAN;
  predConfirmActive=false;predictionStatus=status;
}
// Least-squares slope uses actual timestamps and filtered sensor readings only.
// Prediction is intentionally disabled during drainage: its net falling slope
// must not be mistaken for the next pump-OFF inflow slope.
void updatePrediction(uint32_t at,float level,bool usable) {
  if(outputA>0){resetPrediction("DRAIN_ON");return;}
  if(phase==TRIAL_PREP){resetPrediction("WAIT_START");return;}
  if(!usable || !isfinite(level)){resetPrediction("UNUSABLE");return;}
  if(predCount && (uint32_t)(at-predTimes[predCount-1])>FILTER_MAX_GAP_MS)
    resetPrediction("GAP_RESET");
  while(predCount && ((uint32_t)(at-predTimes[0])>PRED_WINDOW_MS || predCount==PRED_SAMPLES)){
    for(int i=1;i<predCount;i++){predTimes[i-1]=predTimes[i];predLevels[i-1]=predLevels[i];}
    --predCount;
  }
  predTimes[predCount]=at;predLevels[predCount]=level;++predCount;
  predReady=false;predSlope=predictedLevel=activeHorizonS=NAN;predictionStatus="WAIT_10S";
  if(predCount<PRED_MIN_SAMPLES || (uint32_t)(at-predTimes[0])<PRED_MIN_SPAN_MS){
    predConfirmActive=false;return;
  }
  // Centered sums avoid cancellation on AVR, where double is also 32-bit float.
  float mt=0,mh=0;
  for(int i=0;i<predCount;i++){
    mt+=(uint32_t)(predTimes[i]-predTimes[0])*0.001f;mh+=predLevels[i];
  }
  mt/=predCount;mh/=predCount;
  float covariance=0,variance=0;
  for(int i=0;i<predCount;i++){
    float t=(uint32_t)(predTimes[i]-predTimes[0])*0.001f-mt;
    covariance+=t*(predLevels[i]-mh);variance+=t*t;
  }
  if(variance<=0){predConfirmActive=false;return;}
  predSlope=covariance/variance;
  activeHorizonS=horizonForLevel(level);
  predictedLevel=level+activeHorizonS*(predSlope>0?predSlope:0);
  predReady=isfinite(predSlope) && isfinite(predictedLevel);
  predictionStatus=predReady?(predSlope>0?"RISING":"FLAT_OR_FALLING"):"UNUSABLE";
}
bool predictiveStart(uint32_t at) {
  bool candidate=predReady && predSlope>0 && predictedLevel>=BASIC_ON_CM &&
                 latestLevel>DRAIN_OFF_CM;
  if(!candidate){predConfirmActive=false;return false;}
  if(!predConfirmActive){predConfirmActive=true;predConfirmSince=at;}
  predictionStatus="CONFIRMING";
  return (uint32_t)(at-predConfirmSince)>=PRED_CONFIRM_MS;
}
void printHeader() {
  Serial.println(F("time_s,pwm_A,pwm_B,adc_raw,adc_burst,adc_filtered,level_est_cm,sensor_quality,adc_rate_per_s,sensor_rate_cm_s,sensor_net_ml_s,phase,adc_median,filter_mode,trial_id,method,scenario,trend10_cm_s,predicted_cm,prediction_status,pred_horizon_s,pred_mode,drain_policy,drain_stage"));
}
void resetMeasurement() {
  resetPrediction("WAIT_10S");
  windowCount=windowIndex=rateCount=0;
  latestAdc=latestLevel=slopeAdc=slopeLevel=NAN;
  smoothedAdc=latestMedianAdc=NAN;haveSmoothTime=false;filterMode="WARMUP";
  logStartMs=millis();
  lastSampleMs=millis()-SAMPLE_MS;
}
bool validCalibration() {
  if(cal.count>MAX_POINTS)return false;
  for(uint32_t i=0;i<cal.count;i++){
    if(!isfinite(cal.cm[i]) || !isfinite(cal.adc[i]) ||
       cal.cm[i]<CAL_MIN_CM || cal.cm[i]>CAL_MAX_CM || cal.adc[i]<0 || cal.adc[i]>=ADC_RAIL)return false;
    if(i && (cal.cm[i]-cal.cm[i-1]<0.099f ||
             cal.adc[i]-cal.adc[i-1]<MIN_ADC_SEPARATION))return false;
  }
  return true;
}
bool saveCalibration() {
  if(!storageReady || !validCalibration())return false;
  cal.magic=CAL_MAGIC;
  EEPROM.put(0,cal); // updates only changed bytes; no writes during sampling
  CalibrationTable check;
  EEPROM.get(0,check);
  return memcmp(&cal,&check,sizeof(cal))==0;
}
void initializeEmptyCalibration() {
  memset(&cal,0,sizeof(cal));
  cal.magic=CAL_MAGIC;
  Serial.println(saveCalibration()
    ? F("# CALIBRATION_EMPTY: capture actual depths at the new sensor position with c <cm>.")
    : F("# CALIBRATION_EMPTY_RAM_ONLY: check EEPROM."));
}
void loadCalibration() {
  storageReady=EEPROM.length()>=(int)sizeof(cal);
  if(storageReady){
    EEPROM.get(0,cal);
    if(cal.magic==CAL_MAGIC && validCalibration())return;
  }
  // Start empty when the table is missing, old or outside the new range.
  // A valid current-version empty table (z) must stay empty after reboot.
  initializeEmptyCalibration();
}
void printCalibration() {
  Serial.println(F("# PROFILE: sensor cm values are estimates; verify with ruler."));
  Serial.println(F("# Range: 2.2..7.2cm. c <actual cm> replaces/adds a measured point."));
  if(cal.count==2)Serial.println(F("# TWO_POINT_EST: linear model; intermediate depths are not yet validated."));
  Serial.println(F("# actual_depth_cm,adc,segment_adc_per_cm"));
  for(uint32_t i=0;i<cal.count;i++){
    Serial.print(F("# "));Serial.print(cal.cm[i],3);Serial.print(',');Serial.print(cal.adc[i],1);
    Serial.print(',');
    printNumber(i ? (cal.adc[i]-cal.adc[i-1])/(cal.cm[i]-cal.cm[i-1]) : NAN);
    Serial.println();
  }
  Serial.println(F("# LOW_SENS/EDGE_EST: cm/s withheld. run still controls valid level; legacy s/d/a/b are timer only."));
}
float adcToLevel(float adc, float *sensitivity) {
  if(sensitivity)*sensitivity=NAN;
  if(cal.count<2 || !isfinite(adc) || adc<cal.adc[0]-EDGE_ADC_MARGIN ||
     adc>cal.adc[cal.count-1]+EDGE_ADC_MARGIN || adc>=ADC_RAIL)return NAN;
  uint32_t j=1;
  while(j<cal.count-1 && adc>cal.adc[j])++j;
  float gain=(cal.adc[j]-cal.adc[j-1])/(cal.cm[j]-cal.cm[j-1]);
  if(sensitivity)*sensitivity=gain;
  return cal.cm[j-1]+(adc-cal.adc[j-1])/gain;
}
void writePumpOutputs(int a,int b) {
  if(a==outputA && b==outputB)return;
  uint32_t at=millis();
  if(experiment.started && !experiment.finished && trialMode()){
    uint32_t dt=at-experiment.pwmAccountMs;
    if(outputA==DRAIN_PWM)experiment.baseRunMs+=dt;
    else if(outputA==DRAIN_MID_PWM)experiment.midRunMs+=dt;
    else if(outputA==DRAIN_HIGH_PWM)experiment.highRunMs+=dt;
    experiment.pwmAccountMs=at;
    if(outputA>0 && a>0 && outputA!=a)++experiment.pwmChanges;
    if(outputA==0 && a>0){
      ++experiment.drainStarts;experiment.drainOnMs=at;
      if(!isfinite(experiment.firstOnS))experiment.firstOnS=(at-experiment.startMs)/1000.0f;
    }else if(outputA>0 && a==0)experiment.drainRunMs+=at-experiment.drainOnMs;
  }
  // Never put the whole driver to sleep just because ONE channel turns off.
  if((a || b) && !outputA && !outputB){digitalWrite(SLP,HIGH);delayMicroseconds(1000);}
  digitalWrite(AIN2,LOW);digitalWrite(BIN2,LOW);
  analogWrite(AIN1,a);analogWrite(BIN1,b);
  if(!a && !b)digitalWrite(SLP,LOW);
  if((outputA>0)!=(a>0))resetPrediction(a>0?"DRAIN_ON":"WAIT_10S");
  outputA=a;outputB=b;
}
bool allOff() {
  writePumpOutputs(0,0);
  activeChannel='-';activePWM=0;return true;
}
bool pumpOn(char ch,int pwm) {
  allOff();
  if((ch!='A'&&ch!='B') || pwm<1 || pwm>255 ||
     (ch=='A'&&!readyA) || (ch=='B'&&!readyB))return false;
  writePumpOutputs(ch=='A'?pwm:0,ch=='B'?pwm:0);
  activeChannel=ch;activePWM=pwm;return true;
}
void stopOperation(const char *reason) {
  if(trialMode()){finishTrial(reason,true);return;}
  int old=phase;uint32_t at=millis();
  if(old==RUN || old==MANUAL){
    lastRunMs=at-pumpOnMs;lastRunChannel=activeChannel;
    lastRunPWM=activePWM;lastRunValid=lastRunMs>0;
  }
  allOff();
  rateCount=0;slopeAdc=slopeLevel=NAN;
  phase=(old==BEFORE || old==RUN)?AFTER:MONITOR;
  phaseStartMs=at;
  Serial.print(F("# STOP: "));Serial.print(reason);
  if(old==RUN || old==MANUAL){
    Serial.print(F("; trial="));Serial.print(trialId);
    Serial.print(F("; channel="));Serial.print(lastRunChannel);
    Serial.print(F("; pump_run_s="));Serial.print(lastRunMs/1000.0f,3);
    Serial.println(F("; record ruler result with v <start_cm> <end_cm>"));
  } else Serial.println();
}
void startMonitor() {
  if(phase!=MONITOR)stopOperation("MONITOR_COMMAND");
  allOff();phase=MONITOR;dataOutputEnabled=true;resetMeasurement();
  Serial.println(F("# MONITOR: pumps OFF"));printHeader();
}
void startRun(char ch,int seconds,int pwm,bool step) {
  if((ch=='A'&&!readyA)||(ch=='B'&&!readyB)){Serial.println(F("# ERROR: PWM unavailable"));return;}
  allOff();resetMeasurement();dataOutputEnabled=true;
  runLimitMs=(uint32_t)seconds*1000;plannedPWM=pwm;stepChannel=ch;
  lastRunValid=false;++trialId;
  if(step){phase=BEFORE;phaseStartMs=millis();}
  else{
    if(!pumpOn(ch,pwm)){allOff();phase=MONITOR;Serial.println(F("# ERROR: PWM start failed"));return;}
    pumpOnMs=millis();phase=MANUAL;
  }
  Serial.print(step?F("# TIMED_STEP: "):F("# MANUAL_ON: "));
  Serial.print(F("trial="));Serial.print(trialId);Serial.print(F("; channel="));Serial.print(ch);
  Serial.print(F("; seconds="));Serial.print(seconds);Serial.print(F("; pwm="));Serial.println(pwm);
  if(step)Serial.println(F("# Schedule: 5s OFF / requested seconds ON / 15s OFF"));
  Serial.println(F("# TIMER/X STOP ONLY. No sensor level cutoff. Watch water; keep intake submerged."));
  printHeader();
}
void serviceTiming() {
  if(trialMode()){serviceTrialTiming();return;}
  uint32_t now=millis();
  if((phase==RUN || phase==MANUAL) && now-pumpOnMs>=runLimitMs)stopOperation("TIME_LIMIT");
  if(phase==BEFORE && now-phaseStartMs>=BEFORE_MS){
    if(!pumpOn(stepChannel,plannedPWM)){stopOperation("PWM_START_FAILED");return;}
    pumpOnMs=millis();phase=RUN;
    rateCount=0;slopeAdc=slopeLevel=NAN;
    Serial.print(F("# PUMP_ON at "));Serial.println((pumpOnMs-logStartMs)/1000.0f,3);
  }
  if(phase==AFTER && now-phaseStartMs>=AFTER_MS){
    phase=MONITOR;
    Serial.println(F("# END: record ruler start/end with v <start_cm> <end_cm>; q=pause CSV."));
  }
}
void addRateSample(uint32_t at,float adc,float level,bool usable) {
  if(!isfinite(adc) || adc>=ADC_RAIL){rateCount=0;slopeAdc=slopeLevel=NAN;return;}
  if(rateCount==RATE_SAMPLES){
    for(int i=1;i<RATE_SAMPLES;i++){
      rateMs[i-1]=rateMs[i];rateAdc[i-1]=rateAdc[i];
      rateLevel[i-1]=rateLevel[i];rateUsable[i-1]=rateUsable[i];
    } --rateCount;
  }
  rateMs[rateCount]=at;rateAdc[rateCount]=adc;
  rateLevel[rateCount]=level;rateUsable[rateCount]=usable;++rateCount;
  slopeAdc=slopeLevel=NAN;
  if(rateCount<21 || (uint32_t)(at-rateMs[0])<2000)return;
  if((uint32_t)(at-rateMs[0])>5000){rateCount=0;return;} // no slope across missing/blocked data
  double st=0,sa=0,sh=0,stt=0,sta=0,sth=0;bool valid=true;
  for(int i=0;i<rateCount;i++){
    if(i && (uint32_t)(rateMs[i]-rateMs[i-1])>300){rateCount=0;return;}
    double t=(uint32_t)(rateMs[i]-rateMs[0])/1000.0;
    st+=t;sa+=rateAdc[i];stt+=t*t;sta+=t*rateAdc[i];
    if(!rateUsable[i] || !isfinite(rateLevel[i]))valid=false;
    else {sh+=rateLevel[i];sth+=t*rateLevel[i];}
  }
  double den=rateCount*stt-st*st;
  if(den<=0)return;
  slopeAdc=(rateCount*sta-st*sa)/den;
  if(valid)slopeLevel=(rateCount*sth-st*sh)/den;
}
void startCalibration(float cm) {
  allOff();resetMeasurement();phase=CALIBRATE;calTargetCm=cm;calCount=0;
  Serial.println(F("# CAL_CAPTURE: keep depth fixed for 10s; examines spread AND drift."));
}
void finishCalibration() {
  phase=MONITOR;
  float center=medianCopy(calSamples,CAL_SAMPLES);
  float first=medianCopy(calSamples,20),last=medianCopy(calSamples+80,20);
  float sorted[CAL_SAMPLES];memcpy(sorted,calSamples,sizeof(sorted));median(sorted,CAL_SAMPLES);
  float spread=sorted[90]-sorted[10],drift=last-first;
  Serial.print(F("# CAPTURE: cm="));Serial.print(calTargetCm,3);
  Serial.print(F("; adc="));Serial.print(center,1);Serial.print(F("; p90_p10="));Serial.print(spread,1);
  Serial.print(F("; last_minus_first_adc="));Serial.println(drift,1);
  if(spread>MAX_CAL_SPREAD || fabsf(drift)>MAX_CAL_DRIFT || center>=ADC_RAIL || center<=1){
    Serial.println(F("# CAL_REJECTED: signal drift/noise/rail; old profile retained."));return;
  }
  CalibrationTable previous=cal;
  int j=0;while(j<(int)cal.count && cal.cm[j]<calTargetCm-0.02f)++j;
  if(j<(int)cal.count && fabsf(cal.cm[j]-calTargetCm)<=0.02f){cal.cm[j]=calTargetCm;cal.adc[j]=center;}
  else{
    if(cal.count==MAX_POINTS){Serial.println(F("# CAL_REJECTED: table full"));return;}
    for(int i=cal.count;i>j;--i){cal.cm[i]=cal.cm[i-1];cal.adc[i]=cal.adc[i-1];}
    cal.cm[j]=calTargetCm;cal.adc[j]=center;++cal.count;
  }
  if(!validCalibration()){cal=previous;Serial.println(F("# CAL_REJECTED: conflicts with existing points; inspect p."));return;}
  Serial.println(saveCalibration()?F("# CAL_SAVED"):F("# CAL_IN_RAM_ONLY"));
  resetMeasurement();printCalibration();
}
// Return a causal, smoothed ADC estimate. Never substitute a modelled water level.
float filterAdc(float burst,uint32_t at) {
  if(haveSmoothTime && (uint32_t)(at-smoothTimeMs)>FILTER_MAX_GAP_MS){
    windowCount=windowIndex=0;smoothedAdc=latestMedianAdc=NAN;
    rateCount=0;slopeAdc=slopeLevel=NAN;haveSmoothTime=false;
  }
  smoothTimeMs=haveSmoothTime?smoothTimeMs:at;
  windowAdc[windowIndex]=burst;windowIndex=(windowIndex+1)%3;
  if(windowCount<3)++windowCount;
  if(windowCount<3){
    latestMedianAdc=NAN;filterMode="WARMUP";
    smoothTimeMs=at;haveSmoothTime=true;return NAN;
  }
  latestMedianAdc=medianCopy(windowAdc,3);
  // Do not hide a persistent ADC rail behind a gradually decaying filter.
  if(latestMedianAdc>=ADC_RAIL || latestMedianAdc<=1.0f){
    smoothedAdc=NAN;smoothTimeMs=at;haveSmoothTime=true;
    filterMode="RAIL";return latestMedianAdc;
  }
  if(!isfinite(smoothedAdc)){
    smoothedAdc=latestMedianAdc;filterMode="INIT";
  }else{
    float dt=(uint32_t)(at-smoothTimeMs)*0.001f;
    bool fast=fabsf(latestMedianAdc-smoothedAdc)>=FILTER_FAST_DELTA_ADC;
    float tau=fast?FILTER_FAST_TAU_S:FILTER_TAU_S;
    float alpha=dt/(tau+dt);
    smoothedAdc+=alpha*(latestMedianAdc-smoothedAdc);
    filterMode=fast?"FAST":"SMOOTH";
  }
  smoothTimeMs=at;haveSmoothTime=true;
  return smoothedAdc;
}

// Scenario timing is independent of the drain switching and serial row output.
uint32_t scenarioEndMs(int scenario) {
  return scenario==1?300000UL:scenario==2?240000UL:330000UL;
}
int inflowPwm(int scenario,uint32_t elapsed) {
  if(scenario==1)return elapsed<300000UL?102:0;
  if(scenario==2)return elapsed<240000UL?153:0;
  if(elapsed<60000UL)return 102;
  if(elapsed<90000UL)return 204;
  if(elapsed<270000UL)return 255;
  if(elapsed<330000UL)return 102;
  return 0;
}
bool validControlLevel(float burst) {
  return isfinite(latestLevel) && isfinite(latestAdc) && cal.count>=2 &&
         latestAdc>=cal.adc[0]-EDGE_ADC_MARGIN &&
         latestAdc<=cal.adc[cal.count-1]+EDGE_ADC_MARGIN &&
         burst>1 && burst<ADC_RAIL;
}
void printTrialSummary() {
  if(!experiment.exists){Serial.println(F("# NO_TRIAL: use run <method> <scenario>"));return;}
  uint32_t at=experiment.finished?experiment.endMs:millis();
  float seconds=experiment.started?(at-experiment.startMs)/1000.0f:0;
  uint32_t onMs=experiment.drainRunMs;
  if(experiment.started && !experiment.finished && outputA>0)onMs+=at-experiment.drainOnMs;
  Serial.println(F("# SUMMARY_HEADER: trial,method,scenario,result,reason,elapsed_s,start_sensor_cm,end_sensor_cm,max_sensor_cm,above_4_7_s,drain_starts,drain_run_s,first_drain_s,unobserved_s,paused_rows"));
  Serial.print(F("# SUMMARY: "));Serial.print(experiment.id);Serial.print(',');
  Serial.print(experiment.method);Serial.print(',');Serial.print(experiment.scenario);Serial.print(',');
  Serial.print(experiment.finished?(experiment.aborted?"ABORTED":"COMPLETED"):"RUNNING");Serial.print(',');
  Serial.print(experiment.reason);Serial.print(',');Serial.print(seconds,3);Serial.print(',');
  printNumber(experiment.startLevel);Serial.print(',');printNumber(experiment.endLevel);Serial.print(',');
  printNumber(experiment.maxLevel);Serial.print(',');printNumber(experiment.dangerMs/1000.0f);Serial.print(',');
  Serial.print(experiment.drainStarts);Serial.print(',');Serial.print(onMs/1000.0f,3);Serial.print(',');
  printNumber(experiment.firstOnS);Serial.print(',');Serial.print(experiment.missingMs/1000.0f,3);Serial.print(',');
  Serial.println(experiment.pausedRows);
  uint32_t baseMs=experiment.baseRunMs,midMs=experiment.midRunMs,highMs=experiment.highRunMs;
  if(experiment.started && !experiment.finished && trialMode()){
    uint32_t dt=at-experiment.pwmAccountMs;
    if(outputA==DRAIN_PWM)baseMs+=dt;
    else if(outputA==DRAIN_MID_PWM)midMs+=dt;
    else if(outputA==DRAIN_HIGH_PWM)highMs+=dt;
  }
  Serial.println(F("# OUTPUT_SUMMARY_HEADER: trial,drain_policy,prediction_setting_s,pwm173_s,pwm204_s,pwm255_s,pwm_changes"));
  Serial.print(F("# OUTPUT_SUMMARY: "));Serial.print(experiment.id);Serial.print(',');
  Serial.print(drainPolicyName(experiment.outputPolicy));Serial.print(',');
  Serial.print(experiment.predictionMode);Serial.print(',');
  Serial.print(baseMs/1000.0f,3);Serial.print(',');Serial.print(midMs/1000.0f,3);Serial.print(',');
  Serial.print(highMs/1000.0f,3);Serial.print(',');Serial.println(experiment.pwmChanges);
  Serial.println(F("# prediction_setting_s=0 means adaptive; stage times are command durations, NOT electrical energy or delivered flow."));
  Serial.println(F("# Max/depth/risk time are sensor estimates; risk time excludes unobserved gaps. Record ruler start/end separately."));
}
void finishTrial(const char *reason,bool aborted) {
  if(!trialMode())return;
  uint32_t at=millis();
  allOff(); // closes the last drain-ON interval before marking finished
  if(experiment.started)
    experiment.missingMs+=at-experiment.previousSampleMs;
  experiment.endMs=at;
  experiment.endLevel=(experiment.started && at-experiment.lastGoodMs>=SENSOR_LOSS_MS)?NAN:latestLevel;
  experiment.finished=true;experiment.aborted=aborted;experiment.reason=reason;
  phase=MONITOR;dataOutputEnabled=false;
  lastRunValid=false; // do not report a two-pump trial as a single-pump flow test
  Serial.print(F("# TRIAL_END: "));Serial.println(reason);
  printTrialSummary();
  Serial.println(F("# BOTH_PUMPS_OFF; CSV_PAUSED. m=monitor; j=summary; run M S=new trial."));
}
void startTrial(int method,int scenario) {
  if(cal.count<2 || !validCalibration() || cal.cm[0]>fminf(START_LEVEL_CM,DRAIN_OFF_CM) ||
     cal.cm[cal.count-1]<UPPER_STOP_CM){
    Serial.println(F("# START_REJECTED: calibration must cover 2.3..5.7cm. p=inspect; c <cm>=capture at current position."));return;
  }
  allOff();resetMeasurement();lastRunValid=false;dataOutputEnabled=true;
  memset(&experiment,0,sizeof(experiment));
  experiment.exists=true;experiment.method=method;experiment.scenario=scenario;
  experiment.outputPolicy=drainOutputMode;experiment.predictionMode=horizonMode;
  experiment.id=++trialId;experiment.prepMs=millis();experiment.reason="PREPARING";
  experiment.startLevel=experiment.endLevel=experiment.maxLevel=experiment.firstOnS=NAN;
  prepCount=prepIndex=0;phase=TRIAL_PREP;
  Serial.print(F("# TRIAL_PREPARE: method="));Serial.print(method);
  Serial.print(F("; scenario="));Serial.print(scenario);
  Serial.println(F("; 5s pumps OFF; actual initial depth=2.3cm; see OUTPUT_CONFIG for drain PWM"));
  Serial.print(F("# OPERATING_LEVELS: start_cm="));Serial.print(START_LEVEL_CM,3);
  Serial.print(F("; drain_off_cm="));Serial.print(DRAIN_OFF_CM,3);
  Serial.print(F("; start_tolerance_cm="));Serial.println(START_TOLERANCE_CM,3);
  printCalibration();printPredictionConfig();printOutputConfig();printHeader();
}
void serviceTrialTiming() {
  uint32_t now=millis();
  if(phase==TRIAL_PREP){
    if(now-experiment.prepMs<TRIAL_PREP_MS)return;
    if(prepCount<PREP_SAMPLES || now-experiment.lastGoodMs>300){
      finishTrial("START_SENSOR_NOT_READY",true);return;
    }
    float low=prepLevels[0],high=prepLevels[0];
    for(int i=1;i<PREP_SAMPLES;i++){if(prepLevels[i]<low)low=prepLevels[i];if(prepLevels[i]>high)high=prepLevels[i];}
    float center=medianCopy(prepLevels,PREP_SAMPLES);
    if(fabsf(center-START_LEVEL_CM)>START_TOLERANCE_CM ||
       fabsf(latestLevel-START_LEVEL_CM)>START_TOLERANCE_CM){
      finishTrial("START_LEVEL_NOT_2_3CM",true);return;
    }
    if(high-low>START_SPREAD_CM){finishTrial("START_SENSOR_UNSTABLE",true);return;}
    experiment.started=true;experiment.startMs=now;experiment.startLevel=latestLevel;
    experiment.pwmAccountMs=now;
    experiment.endLevel=experiment.maxLevel=latestLevel;experiment.reason="RUNNING";
    experiment.lastGoodMs=experiment.previousSampleMs=now;
    experiment.previousValid=true;experiment.previousLevel=latestLevel;
    phase=TRIAL_RUN;resetPrediction("WAIT_10S");
    writePumpOutputs(0,inflowPwm(experiment.scenario,0));
    Serial.println(F("# SCENARIO_START: time_s=0; inflow B begins; drain A automatic"));return;
  }
  if(now-experiment.startMs>=TRIAL_MAX_MS){finishTrial("MAX_600_SECONDS",true);return;}
  if(now-experiment.lastGoodMs>=SENSOR_LOSS_MS){finishTrial("SENSOR_DATA_LOSS",true);return;}
  uint32_t elapsed=now-experiment.startMs;
  if(elapsed>=scenarioEndMs(experiment.scenario))phase=TRIAL_TAIL;
  writePumpOutputs(outputA,inflowPwm(experiment.scenario,elapsed));
}
void observeTrial(uint32_t at,float burst) {
  bool good=validControlLevel(burst);
  if(phase==TRIAL_PREP){
    if(!good){prepCount=prepIndex=0;return;}
    experiment.lastGoodMs=at;prepLevels[prepIndex]=latestLevel;
    prepIndex=(prepIndex+1)%PREP_SAMPLES;if(prepCount<PREP_SAMPLES)++prepCount;
    return;
  }
  if(!dataOutputEnabled)++experiment.pausedRows;
  uint32_t dt=at-experiment.previousSampleMs;
  if(good && experiment.previousValid && dt<=300){
    float p=experiment.previousLevel,h=latestLevel;
    if(p>DANGER_CM && h>DANGER_CM)experiment.dangerMs+=dt;
    else if((p>DANGER_CM)!=(h>DANGER_CM)){
      // Linear interpolation of a threshold crossing between adjacent samples.
      float fraction=(DANGER_CM-p)/(h-p);
      experiment.dangerMs+=dt*(p>DANGER_CM?fraction:1.0f-fraction);
    }
  }else experiment.missingMs+=dt;
  experiment.previousSampleMs=at;experiment.previousValid=good;
  experiment.previousLevel=good?latestLevel:NAN;
  if(!good)return; // short invalid intervals are counted; 1s loss aborts in timing service
  experiment.lastGoodMs=at;experiment.endLevel=latestLevel;
  if(latestLevel>experiment.maxLevel)experiment.maxLevel=latestLevel;
  if(latestLevel>=UPPER_STOP_CM){finishTrial("UPPER_LEVEL_5_7CM",true);return;}
  int drain=outputA;
  const char *trigger=nullptr;
  if(drain>0){
    if(latestLevel<=DRAIN_OFF_CM)drain=0;
  }else if(experiment.method==3){
    // Same 4.2cm measured-level fallback as method 1, even without a usable slope.
    if(latestLevel>=BASIC_ON_CM)trigger="LEVEL_4_2";
    else if(predictiveStart(at))trigger="PREDICTED_4_2";
  }else if(latestLevel>=(experiment.method==1?BASIC_ON_CM:EARLY_ON_CM)){
    trigger=experiment.method==1?"LEVEL_4_2":"LEVEL_3_2";
  }
  if(trigger)drain=DRAIN_PWM;
  if(drain>0)drain=selectedDrainPwm(latestLevel,outputA,experiment.outputPolicy);
  if(trigger){
    Serial.print(F("# DRAIN_ON: time_s="));Serial.print((at-experiment.startMs)/1000.0f,3);
    Serial.print(F("; trigger="));Serial.print(trigger);
    Serial.print(F("; level_cm="));printNumber(latestLevel);
    Serial.print(F("; trend10_cm_s="));printNumber(predSlope);
    Serial.print(F("; predicted_cm="));printNumber(predictedLevel);
    Serial.print(F("; horizon_s="));printNumber(activeHorizonS);
    Serial.print(F("; pred_mode="));Serial.print(horizonModeName());
    Serial.print(F("; drain_pwm="));Serial.print(drain);
    Serial.print(F("; drain_policy="));Serial.println(drainPolicyName(experiment.outputPolicy));
  }else if(outputA>0 && drain>0 && drain!=outputA){
    Serial.print(F("# DRAIN_PWM_CHANGE: time_s="));Serial.print((at-experiment.startMs)/1000.0f,3);
    Serial.print(F("; from="));Serial.print(outputA);Serial.print(F("; to="));Serial.print(drain);
    Serial.print(F("; level_cm="));printNumber(latestLevel);
    Serial.print(F("; sensor_rate_cm_s="));printNumber(slopeLevel);
    Serial.print(F("; reason="));Serial.println(drain>outputA?F("LEVEL_UP"):F("HYSTERESIS_DOWN"));
  }
  int fill=inflowPwm(experiment.scenario,at-experiment.startMs);
  writePumpOutputs(drain,fill);
  if(at-experiment.startMs>=scenarioEndMs(experiment.scenario) && drain==0)
    finishTrial("SCENARIO_AND_DRAIN_COMPLETE",false);
}

void measure() {
  uint32_t at=millis();
  float a[9];int raw=analogRead(SENSOR_PIN);a[0]=raw;
  for(int i=1;i<9;i++){delayMicroseconds(200);a[i]=analogRead(SENSOR_PIN);}
  float burst=median(a,9);
  float filtered=filterAdc(burst,at);
  float sensitivity=NAN;latestAdc=filtered;latestLevel=adcToLevel(filtered,&sensitivity);
  bool inRange=cal.count>=2 && isfinite(filtered) &&
               filtered>=cal.adc[0] && filtered<=cal.adc[cal.count-1];
  const char *quality=cal.count==2?"TWO_POINT_EST":"PIECEWISE_EST";
  if(windowCount<3)quality="WARMUP";
  else if(filtered>=ADC_RAIL)quality="ADC_SATURATED";
  else if(cal.count<2)quality="UNCALIBRATED";
  else if(filtered<cal.adc[0]-EDGE_ADC_MARGIN)quality="BELOW_CAL_RANGE";
  else if(filtered>cal.adc[cal.count-1]+EDGE_ADC_MARGIN)quality="ABOVE_CAL_RANGE";
  else if(!inRange)quality="EDGE_EST";
  else if(sensitivity+RATE_SENS_EPSILON<MIN_RATE_SENSITIVITY)quality="LOW_SENS";
  bool usable=inRange && isfinite(latestLevel) &&
              sensitivity+RATE_SENS_EPSILON>=MIN_RATE_SENSITIVITY;
  addRateSample(at,filtered,latestLevel,usable);
  updatePrediction(at,latestLevel,usable && burst>1 && burst<ADC_RAIL);
  if(trialMode())observeTrial(at,burst);
  if(dataOutputEnabled){
    float rowTime=(at-logStartMs)/1000.0f;
    if(phase==TRIAL_PREP)rowTime=(at-experiment.prepMs)/1000.0f-TRIAL_PREP_MS/1000.0f;
    else if(phase==TRIAL_RUN || phase==TRIAL_TAIL)rowTime=(at-experiment.startMs)/1000.0f;
    Serial.print(rowTime,3);Serial.print(',');
    Serial.print(outputA);Serial.print(',');Serial.print(outputB);Serial.print(',');
    Serial.print(raw);Serial.print(',');printNumber(burst);Serial.print(',');printNumber(filtered);
    Serial.print(',');printNumber(latestLevel);Serial.print(',');Serial.print(quality);
    Serial.print(',');printNumber(slopeAdc);Serial.print(',');printNumber(slopeLevel);
    Serial.print(',');printNumber(TANK_AREA_CM2*slopeLevel);Serial.print(',');Serial.print(phaseName());
    Serial.print(',');printNumber(latestMedianAdc);Serial.print(',');Serial.print(filterMode);
    Serial.print(',');Serial.print(trialId);Serial.print(',');
    Serial.print(trialMode()?experiment.method:0);Serial.print(',');
    Serial.print(trialMode()?experiment.scenario:0);Serial.print(',');
    printNumber(predSlope);Serial.print(',');printNumber(predictedLevel);Serial.print(',');
    Serial.print(predictionStatus);Serial.print(',');
    printNumber(activeHorizonS);Serial.print(',');Serial.print(horizonModeName());
    Serial.print(',');Serial.print(trialMode()?drainPolicyName(experiment.outputPolicy):"MANUAL_OR_IDLE");
    Serial.print(',');Serial.println(drainStageForPwm(outputA));
  }
  if(phase==CALIBRATE){calSamples[calCount++]=burst;if(calCount==CAL_SAMPLES)finishCalibration();}
}
void printRulerResult(float h0,float h1) {
  if(!lastRunValid){Serial.println(F("# ERROR: no completed pump operation since boot"));return;}
  float dt=lastRunMs/1000.0f,dh=h1-h0,slope=dh/dt;
  Serial.println(F("# RULER_HEADER: trial,channel,pwm,run_s,start_cm,end_cm,delta_cm,avg_slope_cm_s,net_ml_s,pump_abs_L_min"));
  Serial.print(F("# RULER_RESULT: "));Serial.print(trialId);Serial.print(',');Serial.print(lastRunChannel);
  Serial.print(',');Serial.print(lastRunPWM);Serial.print(',');Serial.print(dt,3);
  Serial.print(',');Serial.print(h0,3);Serial.print(',');Serial.print(h1,3);Serial.print(',');Serial.print(dh,3);
  Serial.print(',');Serial.print(slope,5);Serial.print(',');Serial.print(TANK_AREA_CM2*slope,3);
  Serial.print(',');Serial.println(fabsf(TANK_AREA_CM2*slope)*0.06f,3);
  Serial.println(F("# Ruler endpoint average, NOT instantaneous slope or a fitted time constant."));
  Serial.println(F("# Flow assumes fixed area and only this pump changes water volume; post-stop siphoning invalidates run-time-only flow."));
}
void printDeviceInfo() {
  Serial.print(F("# DEVICE: MEGA2560; ADC=10bit; ref=DEFAULT; uptime_s="));Serial.println(millis()/1000.0f,3);
}
void printHelp() {
  Serial.println(F("# h=show prediction mode; h 20=fixed20; h 40=fixed40; h 0=adaptive20..40 by current level."));
  Serial.println(F("# Set h only while idle/pumps OFF. It changes method3 prediction, not methods1/2 control."));
  Serial.println(F("# o=show output policy; o 0=fixed173; o 1=staged173/204/255. Set only idle/pumps OFF."));
  Serial.println(F("# BOOT DEFAULTS: o 1 + h 40; both RAM-only. Calibration survives restart."));
  Serial.println(F("# Staged UP: >=4.0 ->204, >=4.3 ->255. DOWN: <=4.0 ->204, <=3.7 ->173. OFF<=2.3."));
  Serial.println(F("# Output policy is identical for methods1/2/3 and applies to automatic run only."));
  Serial.println(F("# run <method> <scenario>: method 1=ON4.2/OFF2.3; 2=ON3.2/OFF2.3."));
  Serial.println(F("# Method 3: 10s fitted rise -> h+selected_horizon*slope>=4.2 for 0.5s; fallback h>=4.2; OFF2.3."));
  Serial.println(F("# Prediction resets after drain OFF; until ready, the 4.2cm fallback remains active."));
  Serial.println(F("# Example run 3 1. Methods 1/2/3, scenarios 1/2/3. Initial actual depth 2.3cm."));
  Serial.println(F("# Scenario 1: B102 300s. Scenario 2: B153 240s."));
  Serial.println(F("# Scenario 3: B102 60s / B204 30s / B255 180s / B102 60s / OFF."));
  Serial.println(F("# 5s preparation; time_s=0 at inflow start. Tail ends when drain is OFF."));
  Serial.println(F("# run aborts: estimated h>=5.7cm / 1s sensor loss / 600s total / x. j=summary."));
  Serial.println(F("# m=monitor; q=pause CSV; r=resume; x=STOP; p=profile; i=device; ?=help"));
  Serial.println(F("# a 5 [PWM]=drain / b 5 [PWM]=fill, 1..30s. a5/b5 also work."));
  Serial.println(F("# s [seconds] [PWM]=FILL step; d [seconds] [PWM]=DRAIN step; default 30s, 1..60s."));
  Serial.println(F("# t [seconds] [PWM]=alias of s. Steps: 5s OFF / ON / 15s OFF. TIMER ONLY."));
  Serial.println(F("# v <ruler start_cm> <ruler end_cm>: report LAST actual pump operation."));
  Serial.println(F("# c <actual cm>: 10s capture, 2.2..7.2cm. Example: c 4.4. Rejects drift/conflict."));
  Serial.println(F("# e <cm>: remove point. z=clear saved calibration. f=disabled; no default ADC profile for the raised sensor."));
  Serial.println(F("# q does not stop pumps/sampling. Paused rows are NOT saved. New experiment enables CSV."));
}
void handleCommand(char *line) {
  while(isspace((unsigned char)*line))++line;
  if(!*line)return;
  char cmd;
  if(tolower((unsigned char)line[0])=='r' && line[1] && line[2] &&
     tolower((unsigned char)line[1])=='u' && tolower((unsigned char)line[2])=='n' &&
     (!line[3] || isspace((unsigned char)line[3]))){cmd='g';line+=3;}
  else cmd=tolower((unsigned char)*line++);
  float args[2];int count=0;
  while(true){
    while(isspace((unsigned char)*line))++line;
    if(!*line)break;
    if(count==2){Serial.println(F("# ERROR: too many arguments"));return;}
    char *end=nullptr;float x=(float)strtod(line,&end);
    if(end==line || !isfinite(x) || (*end && !isspace((unsigned char)*end))){Serial.println(F("# ERROR: invalid number"));return;}
    args[count++]=x;line=end;
  }
  if(cmd=='?' && !count){printHelp();return;}
  if(cmd=='h'){
    if(!count){printPredictionConfig();return;}
    if(count!=1 || (args[0]!=0 && args[0]!=20 && args[0]!=40)){
      Serial.println(F("# ERROR: h 0 / h 20 / h 40 only"));return;
    }
    if(phase!=MONITOR || outputA || outputB){
      Serial.println(F("# BUSY: horizon unchanged; finish trial or x to stop first"));return;
    }
    horizonMode=(int)args[0];resetPrediction("WAIT_10S");printPredictionConfig();return;
  }
  if(cmd=='o'){
    if(!count){printOutputConfig();return;}
    if(count!=1 || (args[0]!=OUTPUT_FIXED && args[0]!=OUTPUT_STAGED)){
      Serial.println(F("# ERROR: o 0 / o 1 only"));return;
    }
    if(phase!=MONITOR || outputA || outputB){
      Serial.println(F("# BUSY: output policy unchanged; finish trial or x to stop first"));return;
    }
    drainOutputMode=(int)args[0];printOutputConfig();return;
  }
  if(cmd=='p' && !count){printCalibration();return;}
  if(cmd=='i' && !count){printDeviceInfo();return;}
  if(cmd=='j' && !count){printTrialSummary();return;}
  if(cmd=='q' && !count){dataOutputEnabled=false;Serial.println(F("# DATA_PAUSED: control continues; paused rows NOT saved. x=stop."));return;}
  if(cmd=='r' && !count){dataOutputEnabled=true;Serial.println(F("# DATA_RESUMED: clock/filter retained"));printHeader();return;}
  if(cmd=='m' && !count){startMonitor();return;}
  if(cmd=='v' && count==2 && phase!=RUN && phase!=MANUAL && phase!=BEFORE &&
     args[0]>=0 && args[0]<=10 && args[1]>=0 && args[1]<=10){printRulerResult(args[0],args[1]);return;}
  if(phase!=MONITOR){Serial.println(F("# BUSY: wait, or x to stop"));return;}
  if(cmd=='g'){
    if(count!=2 || args[0]!=floorf(args[0]) || args[1]!=floorf(args[1]) ||
       args[0]<1 || args[0]>3 || args[1]<1 || args[1]>3){
      Serial.println(F("# ERROR: run <method 1|2|3> <scenario 1|2|3>"));return;
    }
    startTrial((int)args[0],(int)args[1]);return;
  }
  if(cmd=='z' && !count){
    CalibrationTable old=cal;cal.count=0;
    if(storageReady && !saveCalibration()){cal=old;Serial.println(F("# ERROR: save failed"));return;}
    resetMeasurement();Serial.println(F("# CALIBRATION CLEARED (Mega table only)"));return;
  }
  if(cmd=='f' && !count){
    Serial.println(F("# RESTORE_DISABLED: old-position calibration is invalid. Use c <cm>; z clears points."));return;
  }
  if(cmd=='e' && count==1){
    int found=-1;for(uint32_t i=0;i<cal.count;i++)if(fabsf(cal.cm[i]-args[0])<=0.02f)found=i;
    if(found<0){Serial.println(F("# ERROR: no matching calibration point"));return;}
    for(uint32_t i=found+1;i<cal.count;i++){cal.cm[i-1]=cal.cm[i];cal.adc[i-1]=cal.adc[i];}
    --cal.count;Serial.println(saveCalibration()?F("# POINT_REMOVED"):F("# POINT_REMOVED_RAM_ONLY"));
    resetMeasurement();printCalibration();return;
  }
  if(cmd=='c' && count==1){
    if(args[0]<CAL_MIN_CM || args[0]>CAL_MAX_CM){
      Serial.println(F("# ERROR: actual calibration depth must be 2.2..7.2cm"));return;
    }
    startCalibration(args[0]);return;
  }
  if(cmd!='a'&&cmd!='b'&&cmd!='s'&&cmd!='d'&&cmd!='t'){Serial.println(F("# ERROR: command/arguments; ?=help"));return;}
  bool step=cmd=='s'||cmd=='d'||cmd=='t';
  float sec=count?args[0]:(step?30:5),pwm=count>1?args[1]:255;
  if(sec<1 || sec>(step?60:30) || sec!=floorf(sec) || pwm<1 || pwm>255 || pwm!=floorf(pwm)){
    Serial.println(F("# ERROR: integer seconds (manual 1..30, step 1..60), PWM 1..255"));return;
  }
  startRun(cmd=='a'||cmd=='d'?'A':'B',(int)sec,(int)pwm,step);
}
void readCommands() {
  while(Serial.available()){
    char ch=Serial.read();
    if(ch=='x'||ch=='X'){
      stopOperation("USER_STOP");lineLength=0;discardLine=false;
      while(Serial.available())Serial.read();
      return;
    }
    if(ch=='\r'||ch=='\n'){
      if(!discardLine && lineLength){lineBuffer[lineLength]=0;handleCommand(lineBuffer);}
      lineLength=0;discardLine=false;
    }else if(!discardLine){
      if(lineLength<(int)sizeof(lineBuffer)-1)lineBuffer[lineLength++]=ch;
      else{lineLength=0;discardLine=true;Serial.println(F("# ERROR: command too long"));}
    }
  }
}
void setup() {
  pinMode(SLP,OUTPUT);digitalWrite(SLP,LOW);
  pinMode(AIN1,OUTPUT);digitalWrite(AIN1,LOW);pinMode(AIN2,OUTPUT);digitalWrite(AIN2,LOW);
  pinMode(BIN1,OUTPUT);digitalWrite(BIN1,LOW);pinMode(BIN2,OUTPUT);digitalWrite(BIN2,LOW);
  pinMode(SENSOR_PIN,INPUT);Serial.begin(115200);
  analogReference(DEFAULT);
  readyA=readyB=true;
  (void)analogRead(SENSOR_PIN); // discard first ADC conversion
  allOff();loadCalibration();
  Serial.println(F("# PUMP_CONTROL_METHODS123_R3_STAGED / sensor supply config=5V (not measured) / ADC10bit=0..1023"));
  Serial.println(F("# run=automatic scenario control; legacy s/d/a/b=timer only. x stops BOTH pumps."));
  Serial.println(F("# FILTER_V2: median9 -> median3 -> adaptive EMA; tau=0.15/0.05s; fast delta=3 ADC."));
  Serial.println(F("# CAL_R2: range 2.2..7.2cm; verify saved points with p; c captures; z clears. f disabled."));
  printHelp();printCalibration();printPredictionConfig();printOutputConfig();printDeviceInfo();startMonitor();
}
void loop() {
  readCommands();serviceTiming();
  if((uint32_t)(millis()-lastSampleMs)>=SAMPLE_MS){lastSampleMs=millis();measure();}
  serviceTiming();delay(1);
}

