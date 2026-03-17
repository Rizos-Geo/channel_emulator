#ifndef NTN_PHYSICS_H
#define NTN_PHYSICS_H

#include <string>

// A neat package to hold our calculated physics results
struct NtnConfig {
    bool success;         // Did the files load correctly?
    int delay_us;         // The calculated propagation delay
    double distance_km;   // The calculated link distance
    double path_loss_dl_db; // Downlink Path Loss   
    double path_loss_ul_db; // Uplink Path Loss
    double samp_rate;     // Sample rate (optional, can be used to auto-configure the flowgraph)
    // We can easily add 'double doppler_hz' here later!
};

// The function we will call from main.cpp
NtnConfig calculate_ntn_parameters(const std::string& gnb_yaml_file, const std::string& ue_ini_file, double samp_rate);

#endif // NTN_PHYSICS_H