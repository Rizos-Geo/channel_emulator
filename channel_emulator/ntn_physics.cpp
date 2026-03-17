#include "ntn_physics.h"
#include <yaml-cpp/yaml.h>
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/ini_parser.hpp>
#include <algorithm>
#include <cmath>
#include <complex>
#include <iostream>
#include <random>

// Internal structure just for math
struct vec3 { double x, y, z; };

// Math: Convert LLA to ECEF
vec3 lla_to_ecef(double lat, double lon, double alt_km) {
    const double a = 6378.137; // Earth Radius in km
    const double e = 0.08181919;
    double lat_rad = lat * M_PI / 180.0;
    double lon_rad = lon * M_PI / 180.0;
    
    double N = a / std::sqrt(1 - e * e * std::pow(std::sin(lat_rad), 2));
    double x = (N + alt_km) * std::cos(lat_rad) * std::cos(lon_rad);
    double y = (N + alt_km) * std::cos(lat_rad) * std::sin(lon_rad);
    double z = ((1 - e * e) * N + alt_km) * std::sin(lat_rad);
    
    return {x, y, z};
}

// The main calculation function
NtnConfig calculate_ntn_parameters(const std::string& gnb_yaml_file, const std::string& ue_ini_file, double samp_rate) {
    NtnConfig result;
    result.success = false;

    if (gnb_yaml_file.empty() || ue_ini_file.empty()) {
        return result; // Files not provided, return failure gracefully
    }

    try {
        // 1. Read GNB ECEF from YAML
        YAML::Node gnb_cfg = YAML::LoadFile(gnb_yaml_file);
        vec3 gnb_pos;
        gnb_pos.x = gnb_cfg["ntn"]["ephemeris_info_ecef"]["pos_x"].as<double>() / 1000.0;
        gnb_pos.y = gnb_cfg["ntn"]["ephemeris_info_ecef"]["pos_y"].as<double>() / 1000.0;
        gnb_pos.z = gnb_cfg["ntn"]["ephemeris_info_ecef"]["pos_z"].as<double>() / 1000.0;

        // 2. Read UE LLA from INI
        boost::property_tree::ptree ue_cfg;
        boost::property_tree::ini_parser::read_ini(ue_ini_file, ue_cfg);
        double ue_lat = ue_cfg.get<double>("ntn_ground_position.latitude", 0.0);
        double ue_lon = ue_cfg.get<double>("ntn_ground_position.longitude", 0.0);
        double ue_alt_km = ue_cfg.get<double>("ntn_ground_position.altitude", 0.0) / 1000.0;
        // Get the sampling rate from the INI if it exists, otherwise default to 5.76 MHz
        result.samp_rate = ue_cfg.get<double>("rf.srate", 5.76e6);
        // 3. Convert UE to ECEF
        vec3 ue_pos = lla_to_ecef(ue_lat, ue_lon, ue_alt_km);

        // 4. Calculate Distance and Delay
        result.distance_km = std::sqrt(std::pow(gnb_pos.x - ue_pos.x, 2) + 
                                       std::pow(gnb_pos.y - ue_pos.y, 2) + 
                                       std::pow(gnb_pos.z - ue_pos.z, 2));
        
        const double C_KM_S = 299792.458;
        // Match the Python logic exactly!
        double one_way_us = (result.distance_km / C_KM_S) * 1e6;
        double srate_mhz = samp_rate / 1000000.0;
        double sug_delay = one_way_us + (10.5 + (23.0 / srate_mhz));
        result.delay_us = static_cast<int>(sug_delay);

        // 5. Calculate Free Space Path Loss (FSPL)
        // Try to read the downlink frequency from the UE config 
        int band = ue_cfg.get<int>("rat.nr.band", 255); 

        double dl_freq_hz = 0.0;
        double ul_freq_hz = 0.0;
        switch (band) {
            case 255:
                dl_freq_hz = 1525000000.0; 
                ul_freq_hz = 1626500000.0;
                break;
            case 256:
                dl_freq_hz = 2170000000.0;
                ul_freq_hz = 1980000000.0;
                break; 
            default:
                dl_freq_hz = 1525000000.0; 
                ul_freq_hz = 1626500000.0;
                break;
        }
        double dl_freq_mhz = dl_freq_hz / 1000000.0;
        double ul_freq_mhz = ul_freq_hz / 1000000.0;

        // FSPL Equation
        result.path_loss_dl_db = 32.44 + (20.0 * std::log10(result.distance_km)) + (20.0 * std::log10(dl_freq_mhz)) - 50; // the -50 db is to emulate the real antenas
        result.path_loss_ul_db = 32.44 + (20.0 * std::log10(result.distance_km)) + (20.0 * std::log10(ul_freq_mhz)) - 50;
        // force it to 0 dB so the ZMQ link survives!!!!!!!!!!!!!!!!1
        // result.path_loss_dl_db = 0.86113e-08;
        // result.path_loss_ul_db = 0.86113e-08;
        // result.path_loss_dl_db = 0;
        // result.path_loss_ul_db = 0;
        result.success = true;

        std::cout << "[Physics Engine] Config files parsed successfully." << std::endl;
        std::cout << " -> Link Distance: " << result.distance_km << " km" << std::endl;
        std::cout << " -> Auto-Set Delay: " << result.delay_us << " us" << std::endl;
        std::cout << " -> Downlink Loss: " << result.path_loss_dl_db << " dB (@ " << dl_freq_mhz << " MHz)" << std::endl;
        std::cout << " -> Uplink Loss:   " << result.path_loss_ul_db << " dB (@ " << ul_freq_mhz << " MHz)" << std::endl;

    } catch (const std::exception& e) {
        std::cerr << "[Physics Engine] Error parsing files: " << e.what() << std::endl;
    }

    return result;
}

std::complex<double> RicianFadingModel::generate_complex_gaussian()
{
    return std::complex<double>(gaussian_dist(gen) / std::sqrt(2.0),
                                gaussian_dist(gen) / std::sqrt(2.0));
}

RicianFadingModel::RicianFadingModel(double correlation_coef, double k_factor_db) :
  rho(correlation_coef),
  K_linear(std::pow(10.0, k_factor_db / 10.0)),
  h_sc_prev(0.0, 0.0),
  gen(std::random_device{}()),
  gaussian_dist(0.0, 1.0)
{
    if (rho < -1.0 || rho > 1.0) {
        std::cerr << "[RicianFadingModel] Warning: rho=" << rho
                  << " is outside [-1, 1]. Clamping to keep the process stable." << std::endl;
        rho = std::max(-1.0, std::min(1.0, rho));
    }
    if (K_linear < 0.0) {
        std::cerr << "[RicianFadingModel] Warning: invalid K-factor computed. Forcing K=0." << std::endl;
        K_linear = 0.0;
    }

    h_sc_prev = generate_complex_gaussian();

    std::cerr << "[RicianFadingModel] Initialized with rho=" << rho
              << ", K_linear=" << K_linear << std::endl;
}

std::complex<double> RicianFadingModel::get_next_tap()
{
    const std::complex<double> w_k = generate_complex_gaussian();
    const std::complex<double> h_sc_next = (rho * h_sc_prev) + (std::sqrt(1.0 - rho * rho) * w_k);
    h_sc_prev = h_sc_next;

    const double los_mag = std::sqrt(K_linear / (K_linear + 1.0));
    const double sc_mag = std::sqrt(1.0 / (K_linear + 1.0));
    return los_mag + (sc_mag * h_sc_next);
}

RicianFadingGRBlock::sptr RicianFadingGRBlock::make(double rho, double k_factor_db, float attenuation)
{
    return std::make_shared<RicianFadingGRBlock>(rho, k_factor_db, attenuation);
}

RicianFadingGRBlock::RicianFadingGRBlock(double rho, double k_factor_db, float attenuation) :
  gr::sync_block("RicianFadingGRBlock",
                 gr::io_signature::make(1, 1, sizeof(std::complex<float>)),
                 gr::io_signature::make(1, 1, sizeof(std::complex<float>))),
  fading_model(rho, k_factor_db),
  linear_attenuation(attenuation)
{
        std::cerr << "[RicianFadingGRBlock] Created with attenuation=" << linear_attenuation
                            << ", rho=" << rho << ", K_dB=" << k_factor_db << std::endl;
}

int RicianFadingGRBlock::work(int noutput_items,
                              gr_vector_const_void_star& input_items,
                              gr_vector_void_star& output_items)
{
    const auto* in = static_cast<const std::complex<float>*>(input_items[0]);
    auto* out = static_cast<std::complex<float>*>(output_items[0]);

    // 1. Generate ONE fading tap for this entire block of time
    const std::complex<double> raw_tap = fading_model.get_next_tap();
    const std::complex<double> scaled_tap = raw_tap * static_cast<double>(linear_attenuation);
    const std::complex<float> final_tap(static_cast<float>(scaled_tap.real()), 
                                        static_cast<float>(scaled_tap.imag()));

    // Print one tap snapshot once per block instance so users can verify runtime behavior.
    static bool printed_once = false;
    if (!printed_once) {
        std::cerr << "[RicianFadingGRBlock] First tap=" << final_tap
                  << ", noutput_items=" << noutput_items << std::endl;
        printed_once = true;
    }

    // 2. Apply that single tap to all samples in the block
    for (int i = 0; i < noutput_items; ++i) {
        out[i] = in[i] * final_tap;
    }

    return noutput_items;
}