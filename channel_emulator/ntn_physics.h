#ifndef NTN_PHYSICS_H
#define NTN_PHYSICS_H

#include <string>
#include <gnuradio/sync_block.h>
#include <gnuradio/io_signature.h>
#include <complex>
#include <memory> // for std::shared_ptr
#include <random>

// First-order Rician fading process with configurable temporal correlation.
class RicianFadingModel {
private:
    double rho;
    double K_linear;
    std::complex<double> h_sc_prev;
    std::mt19937 gen;
    std::normal_distribution<double> gaussian_dist;

    std::complex<double> generate_complex_gaussian();

public:
    // correlation_coef: temporal correlation in [-1, 1], k_factor_db: Rician K-factor in dB.
    RicianFadingModel(double correlation_coef, double k_factor_db);

    // Returns the next complex channel coefficient (unit average power before attenuation).
    std::complex<double> get_next_tap();
};

// GNU Radio block that multiplies each input sample by a slowly varying Rician tap.
class RicianFadingGRBlock : public gr::sync_block {
private:
    RicianFadingModel fading_model;
    float linear_attenuation;

public:
    // Standard GNU Radio alias for shared pointers
    using sptr = std::shared_ptr<RicianFadingGRBlock>;

    // Factory function to create the block
    static sptr make(double rho, double k_factor_db, float attenuation);

    // Constructor
    RicianFadingGRBlock(double rho, double k_factor_db, float attenuation);

    // Processing function
    int work(int noutput_items,
             gr_vector_const_void_star &input_items,
             gr_vector_void_star &output_items) override;
};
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