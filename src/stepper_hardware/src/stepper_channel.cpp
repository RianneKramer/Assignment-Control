#include "stepper_hardware/stepper_channel.hpp"
#include <string>
#include <stdexcept>

//let op moet in radialen


namespace stepper_hardware{ 

void StepperChannel::check(PhidgetReturnCode rc, const char * action){

    if (rc == EPHIDGET_OK) return;
    throw std::runtime_error(std::string(action) + ": code " + std::to_string(int(rc)));
}

void StepperChannel::ensureHealthy() const
{
  if (fault_.load()) {
    throw std::runtime_error("Kanaalfout of losgekoppeld");
  }
}

void CCONV StepperChannel::onError(PhidgetHandle, void * ctx, Phidget_ErrorEventCode, const char*) {
    static_cast<std::atomic<bool> *>(ctx)->store(true);
}

void CCONV StepperChannel::onDetach(PhidgetHandle, void * ctx) {
    static_cast<std::atomic<bool> *>(ctx)->store(true);
}

void StepperChannel::openChannel(const PhidgetParams & params)
{
    auto ph = (PhidgetHandle)ch_;
    check(Phidget_setDeviceSerialNumber(ph, params.hub_serial), "serial");
    check(Phidget_setHubPort(ph, params.hub_port), "hub port");
    check(Phidget_setChannel(ph, params.channel), "channel");
    check(Phidget_setIsHubPortDevice(ph, 0), "VINT device");
    check(Phidget_setOnErrorHandler(ph, StepperChannel::onError, &fault_), "error");
    check(Phidget_setOnDetachHandler(ph, StepperChannel::onDetach, &fault_), "detach");        
    check(Phidget_openWaitForAttachment(ph, 5000), "open");
    ensureHealthy();
}

//close() wordt hier in beiden gevallen aangeroepen, door de constructor of deconstructor
StepperChannel::StepperChannel(const PhidgetParams & params){
    try{
        check(PhidgetStepper_create(&ch_), "create");
        openChannel(params);
    } catch(...){
        close(); //zo draait deconstructor niet als constructor faalt
        throw;
    }
}

StepperChannel::~StepperChannel(){
    close();
}

//configure zoals bij practicum uitgelegd
void StepperChannel::configure(const PhidgetParams & params){
    params_ = params;
    check(PhidgetStepper_setEngaged(ch_, 0), "disengage");
    check(PhidgetStepper_setControlMode(ch_, CONTROL_MODE_STEP), "STEP");
    check(PhidgetStepper_setRescaleFactor(ch_, params.rescale), "rescale");
    check(PhidgetStepper_setCurrentLimit(ch_, params.move_current), "current");
    check(PhidgetStepper_setHoldingCurrentLimit(ch_, params.hold_current),
          "holding current");
    check(PhidgetStepper_setAcceleration(ch_, params.acceleration), "acceleration");
    check(PhidgetStepper_setVelocityLimit(ch_, params.velocity_limit), "velocity limit");
    check(PhidgetStepper_setDataInterval(ch_, params.data_interval_ms), "data interval");

    // Geen homing: de stilstaande beginpositie wordt softwarematig nul
    double pos = 0;
    check(PhidgetStepper_getPosition(ch_, &pos), "position");
    check(PhidgetStepper_addPositionOffset(ch_, -pos), "zero");
    check(PhidgetStepper_setTargetPosition(ch_, 0.0), "initial target");
    //check(PhidgetStepper_enableFailsafe(ch_, params.failsafe_ms), "failsafe");
    ensureHealthy();
    check(PhidgetStepper_setEngaged(ch_, 1), "engage");
}

void StepperChannel::enableFailsafe(int ms)
{
  check(PhidgetStepper_enableFailsafe(ch_, ms), "failsafe");
}

//is niet nodig
// bool StepperChannel::fault() const
// {
//   return fault_.load();
// }

double StepperChannel::position() const{
    double pos = 0;
    check(PhidgetStepper_getPosition(ch_, &pos), "position");
    return pos;
}

double StepperChannel::velocity() const{
    double vel = 0;
    check(PhidgetStepper_getVelocity(ch_, &vel), "velocity");
    return vel;
}

void StepperChannel::setTargetPosition(double pos){
    check(PhidgetStepper_setTargetPosition(ch_, pos), "target position");
}

void StepperChannel::setVelocity(double vel){
    check(PhidgetStepper_setVelocityLimit(ch_, vel), "velocity"); 
}

bool StepperChannel::isMoving() const{
  int moving = 1;
  check(PhidgetStepper_getIsMoving(ch_, &moving), "moving");
  return moving != 0;
}

//Wordt geswitcht naar position modus
void StepperChannel::setPositionMode()
{
  if (isMoving()) {
    throw std::runtime_error("Eerst stoppen voor moduswissel");
  }
  check(PhidgetStepper_setEngaged(ch_, 0), "disengage");
  check(PhidgetStepper_setControlMode(ch_, CONTROL_MODE_STEP), "STEP");
  check(PhidgetStepper_setVelocityLimit(ch_, params_.velocity_limit), "velocity limit");

  double pos = 0;  // doel = huidige positie, zodat de motor niet onverwacht beweegt
  check(PhidgetStepper_getPosition(ch_, &pos), "position");
  check(PhidgetStepper_setTargetPosition(ch_, pos), "hold target");

  check(PhidgetStepper_setEngaged(ch_, 1), "engage");
}

// geswitcht naar velocity modus, eerst snelheid op 0 voor modus wissel (practicum)
void StepperChannel::setVelocityMode()
{
  if (isMoving()) {
    throw std::runtime_error("Eerst stoppen (snelheid 0) voor moduswissel");
  }
  check(PhidgetStepper_setEngaged(ch_, 0), "disengage");
  check(PhidgetStepper_setVelocityLimit(ch_, 0.0), "zero speed");
  check(PhidgetStepper_setControlMode(ch_, CONTROL_MODE_RUN), "RUN");
  check(PhidgetStepper_setEngaged(ch_, 1), "engage");
}

void StepperChannel::resetFailsafe(){
    
  check(PhidgetStepper_resetFailsafe(ch_), "reset failsafe");
}

void StepperChannel::release()
{
  if (!ch_) {return;}
  PhidgetStepper_setEngaged(ch_, 0);  
}

void StepperChannel::close(){
    if (!ch_) return;
    PhidgetStepper_setEngaged(ch_, 0); //zonder check()
    Phidget_close((PhidgetHandle)ch_);
    PhidgetStepper_delete(&ch_);
    ch_= nullptr;

}

}
