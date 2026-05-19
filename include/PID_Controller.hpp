#ifndef PID_CONTROLLER_H_PP
#define PID_CONTROLLER_H_PP

class PID_Controller {
    public:
        PID_Controller(float kp, float ki, float kd, float dt);

        int compute(float setpoint, float input,float new_setpoint);
        void setTunings(float kp, float ki, float kd);
        void stop(){
            integral = 0;
            last_error = 0;
            start = false;
            
        }
        void restart(){
            if (!start){
                start = true;
                integral = 0;
                last_error = 0;
            }
                
        }
    private:
        float kp;
        float ki;
        float kd;
        float dt;
        float integral;
        float last_error;
        int pid_output;
        bool start = false;
};
#endif
