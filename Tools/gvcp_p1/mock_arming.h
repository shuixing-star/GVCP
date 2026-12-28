// Compile real monitor/startup methods against a simulated Rover arming backend.
namespace AP_Notify { struct { bool pre_arm_check=true; } flags; }
struct {
    struct { GVCP gvcp; } g2;
    int mode_manual=0;
    int *control_mode=&mode_manual;
} rover;
struct AP_Arming_Rover {
    enum class Method { GVCP_LOCAL, MAVLINK };
    bool armed=false;
    bool permit=true;
    void gvcp_monitor();
    void gvcp_startup();
    #include "request.inc"
    bool arm(Method method,bool checks) {
        assert(checks);
        #include "jump_check.inc"
        if (!permit) return false;
        armed=true;
        #include "jump_clear.inc"
        gvcp_cancel_restart();
        return true;
    }
    bool disarm(Method,bool) {
        gvcp_cancel_restart();
        rover.g2.gvcp.stop();
        armed=false;
        return true;
    }
};
#include "monitor.inc"
