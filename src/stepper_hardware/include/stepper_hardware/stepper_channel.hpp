#ifndef STEPPER_HARDWARE__STEPPER_CHANNEL_HPP_
#define STEPPER_HARDWARE__STEPPER_CHANNEL_HPP_

#include <phidget22.h>
#include <atomic>

namespace stepper_hardware{

struct PhidgetParams{
    int hub_serial{750313}; // is een voorbeeld
    int hub_port{0};
    int channel{0};
    double rescale{1.8 / 16.0};
    double move_current{0.35};
    double hold_current{0.10};
    double acceleration{180.0};
    double velocity_limit{90.0};
    double data_interval_ms{20};
    double failsafe_ms{1000};
};

class StepperChannel {
    public:
    explicit StepperChannel(const PhidgetParams & params);
    ~StepperChannel();

    // kopieren verbieden om te voorkomen dat meerdere objecten zelfde channel gebruikt
    StepperChannel(const StepperChannel &) = delete;
    StepperChannel & operator=(const StepperChannel &) = delete;

     PhidgetStepperHandle handle() const {return ch_;}
   // bool fault() const {return fault_.load();}
    void ensureHealthy() const;


    static void check(PhidgetReturnCode rc, const char * action);
    void configure(const PhidgetParams & params);
    void enableFailsafe(int ms);
    void setPositionMode(); 
    void setVelocityMode();
    void setTargetPosition(double pos);
    void setVelocity(double vel);
    double position() const;
    double velocity() const;
    bool isMoving() const;
    void resetFailsafe();
    void release();

    

    private:
    void openChannel(const PhidgetParams & params);
    void close();

    static void CCONV onError(PhidgetHandle, void * ctx, Phidget_ErrorEventCode, const char *);
    static void CCONV onDetach(PhidgetHandle, void * ctx);

    PhidgetStepperHandle ch_{nullptr};
    std::atomic<bool> fault_{false};
    PhidgetParams params_;
};
}

#endif // STEPPER_HARDWARE__STEPPER_CHANNEL_HPP_