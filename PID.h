class IncrementPID
{
    private:
        double u_p=0.0; // previous output 
        double u=0.0;   // current output
        double du=0.0;  // increment output
        double err_0=0.0; // err(n), current error
        double err_1=0.0; // err(n-1), last error
        double err_2=0.0; // err(n-2), last two error

        double kp=1.0; // pid param-kp
        double ki=0.0; // pid param-ki
        double kd=0.0; // pid param-kd
        double output_min=-1.0; // max output
        double output_max=0.0; // min output

        double time_sec_prev=0,time_sec;
        double dt_sec;
    public:
        /**
        * @brief Initialize IncrementPID Obj 
        * @param Kp(double) pid param-kp 
        * @param Ki(double) pid param-ki 
        * @param Kd(double) pid param-kd
        * @param OutputMin(double) min output 
        * @param OutputMax(double) max output 
        * @return void
        **/
        IncrementPID(double Kp,double Ki,double Kd,double OutputMin,double OutputMax)
        {
            kp = Kp; ki = Ki; kd = Kd; output_min = OutputMin; output_max = OutputMax;
            u_p = 0;err_0 = 0; err_1 = 0;err_2 = 0;
        }

        /**
        * @brief calculate the output depand on the current err 
        * @param err(double) Error = Expected Value - Current Feedback 
        * @param dt_sec(double) the time interval(seconds) from last time of calling this func
        * @return double u(n)=constrain{ kp*e(n) + ki*dt*sum[e(n)] + kd/dt*[e(k)-e(k-1)] , u_min, u_max}
        **/
        double run(double err,double dt_sec)
        {
            err_2 = err_1; err_1 = err_0; err_0 = err;
            du = kp*(err_0-err_1) + ki*dt_sec*err_0 + (kd/dt_sec)*(err_0 + err_2 - err_1 - err_1);
            u = u_p + du; u_p = u;
            return constrain(u,output_min,output_max);
        }

        /**
        * @brief calculate the output depand on the current err 
        * @param err(double) Error = Expected Value - Current Feedback 
        * @return double u(n)=constrain{ kp*e(n) + ki*dt*sum[e(n)] + kd/dt*[e(k)-e(k-1)] , u_min, u_max}
        **/
        double pid(double err)
        {
            time_sec= ((double)millis())/1000.0;
            dt_sec  = time_sec  - time_sec_prev;
            time_sec_prev  = time_sec;
            // double dt_sec
            err_2 = err_1; err_1 = err_0; err_0 = err;
            du = kp*(err_0-err_1) + ki*dt_sec*err_0 + (kd/dt_sec)*(err_0 + err_2 - err_1 - err_1);
            u = u_p + du; u_p = u;
            return constrain(u,output_min,output_max);
        }
};
