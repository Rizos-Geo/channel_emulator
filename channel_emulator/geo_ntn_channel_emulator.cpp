#include <gnuradio/top_block.h>
#include <gnuradio/blocks/delay.h>
#include <gnuradio/blocks/throttle.h>
#include <gnuradio/zeromq/req_source.h>
#include <gnuradio/zeromq/rep_sink.h>
#include <gnuradio/channels/channel_model.h>

#include <boost/program_options.hpp>
#include <csignal>
#include <cmath>
#include <vector>
#include <iostream>
#include <complex>
#include "ntn_physics.h"

namespace po = boost::program_options;

// Global top block pointer so the signal handler can access it
gr::top_block_sptr tb;

void sig_handler(int sn) {
    if (tb) {
        std::cout << "\nCaught signal, stopping flowgraph..." << std::endl;
        tb->stop();
        tb->wait();
    }
    std::exit(0);
}

int main(int argc, char **argv) {
    // Config names strings
    std::string gnb_yaml_file = "";
    std::string ue_ini_file = "";
    // Default parameters
    int channel_delay_us = 0;
    double samp_rate = 5.76e6;
    // Physics Parameters
    double path_loss_dl_db = 0.0;
    double path_loss_ul_db = 0.0;
    double doppler_hz = 0.0;
    double noise_ampl = 0.001; // Default to a very low background noise
    // Argument parsing
    po::options_description desc("GEO NTN Channel Emulator Options");
    desc.add_options()
        ("help,h", "Print help messages")
        ("gnb-yaml", po::value<std::string>(&gnb_yaml_file)->default_value(""), "Path to GNB YAML")
        ("ue-ini", po::value<std::string>(&ue_ini_file)->default_value(""), "Path to UE INI")   
        ("channel-delay-us", po::value<int>(&channel_delay_us)->default_value(0), "Set channel_delay_us [default=0]")
        ("samp-rate", po::value<double>(&samp_rate)->default_value(5.76e6), "Set samp_rate [default=5.76e6]")
        ("path-loss-dl-db", po::value<double>(&path_loss_dl_db)->default_value(0.0), "Set path_loss_dl_db [default=0.0]")
        ("path-loss-ul-db", po::value<double>(&path_loss_ul_db)->default_value(0.0), "Set path_loss_ul_db [default=0.0]")
        ("doppler-hz", po::value<double>(&doppler_hz)->default_value(0.0), "Set doppler_hz [default=0.0]")
        ("noise-amp", po::value<double>(&noise_ampl)->default_value(0), "Set noise amplitude for the channel [default=0.001]");
        

    po::variables_map vm;
    try {
        po::store(po::parse_command_line(argc, argv, desc), vm);
        po::notify(vm);
    } catch (const po::error &e) {
        std::cerr << "Error parsing arguments: " << e.what() << std::endl;
        return 1;
    }

    if (vm.count("help")) {
        std::cout << desc << std::endl;
        return 0;
    }
    
    // Auto-Calculate Delay and Path Loss from Config Files using new module
    NtnConfig auto_config = calculate_ntn_parameters(gnb_yaml_file, ue_ini_file, samp_rate);
    if (auto_config.success) {
        // Override the command line parameters with the real physics values
        samp_rate = auto_config.samp_rate;
        channel_delay_us = auto_config.delay_us;
        path_loss_dl_db  = auto_config.path_loss_dl_db;
        path_loss_ul_db  = auto_config.path_loss_ul_db;
    } else if (!gnb_yaml_file.empty() || !ue_ini_file.empty()) {
        std::cout << "Falling back to manual settings." << std::endl;
    }
    // Derived Variables
    // 1. Delay 
    int channel_delay_samples = static_cast<int>(samp_rate * 1e-6 * channel_delay_us);
    // 2. Path Loss -> Linear Taps
    float linear_attenuation_dl = std::pow(10.0f, -path_loss_dl_db / 20.0f);
    float linear_attenuation_ul = std::pow(10.0f, -path_loss_ul_db / 20.0f);
    std::vector<std::complex<float>> taps_dl = { std::complex<float>(linear_attenuation_dl, 0.0f) };
    std::vector<std::complex<float>> taps_ul = { std::complex<float>(linear_attenuation_ul, 0.0f) };

    // 3. Doppler -> Normalized Frequency Offset
    float norm_doppler = doppler_hz / samp_rate;

    std::cout << "--- NTN Channel Emulator Config ---" << std::endl;
    std::cout << "sample_rate: " << samp_rate << " Hz" << std::endl;
    std::cout << "Delay Samples: " << channel_delay_samples << std::endl;
    std::cout << "Attenuation (Linear_dl): " << linear_attenuation_dl << std::endl;
    std::cout << "Attenuation (Linear_ul): " << linear_attenuation_ul << std::endl;
    std::cout << "Doppler Offset (Norm): " << norm_doppler << std::endl;
    std::cout << "Noise Amplitude: " << noise_ampl << std::endl;
    std::cout << "-----------------------------------" << std::endl;
    // Create the top block
    tb = gr::make_top_block("GEO NTN Channel Emulator");

    // Complex float size
    size_t itemsize = sizeof(std::complex<float>);

    // Initialize Blocks
    // ==================================================
    // ZeroMQ REQ Sources (cast string literals to char* to satisfy GR API)
    auto zeromq_req_source_0   = gr::zeromq::req_source::make(itemsize, 1, (char*)"tcp://127.0.0.1:2000", 100, false, -1, false);
    auto zeromq_req_source_0_0 = gr::zeromq::req_source::make(itemsize, 1, (char*)"tcp://127.0.0.1:2101", 100, false, -1, false);

    // Throttles
    auto blocks_throttle_0   = gr::blocks::throttle::make(itemsize, samp_rate, true);
    auto blocks_throttle_0_0 = gr::blocks::throttle::make(itemsize, samp_rate, true);
    
    // Initialize our custom fading blocks from the physics module
    auto fading_block_dl = RicianFadingGRBlock::make(0.95, 10.0, linear_attenuation_dl);
    auto fading_block_ul = RicianFadingGRBlock::make(0.95, 10.0, linear_attenuation_ul);

    // Native GR channel model handles just the Doppler/AWGN now
    std::vector<std::complex<float>> taps_flat = { std::complex<float>(1.0f, 0.0f) };
    auto channel_model_0   = gr::channels::channel_model::make(noise_ampl, norm_doppler, 1.0, taps_flat);
    auto channel_model_0_0 = gr::channels::channel_model::make(noise_ampl, norm_doppler, 1.0, taps_flat);
    // Delays
    auto blocks_delay_0   = gr::blocks::delay::make(itemsize, channel_delay_samples);
    auto blocks_delay_0_0 = gr::blocks::delay::make(itemsize, channel_delay_samples);

    // ZeroMQ REP Sinks (cast string literals to char* to satisfy GR API)
    auto zeromq_rep_sink_0   = gr::zeromq::rep_sink::make(itemsize, 1, (char*)"tcp://127.0.0.1:2100", 100, false, -1, true);
    auto zeromq_rep_sink_0_0 = gr::zeromq::rep_sink::make(itemsize, 1, (char*)"tcp://127.0.0.1:2001", 100, false, -1, true);

// ==================================================
    // Connections
    // ==================================================
    // Path 0: Source -> Throttle -> Channel Physics -> Delay -> Sink
    tb->connect(zeromq_req_source_0, 0, blocks_throttle_0, 0);
    tb->connect(blocks_throttle_0,   0, channel_model_0,   0);
    tb->connect(channel_model_0,     0, fading_block_dl,   0);
    tb->connect(fading_block_dl,     0, blocks_delay_0,    0);
    tb->connect(blocks_delay_0,      0, zeromq_rep_sink_0, 0);

    // Path 0_0
    tb->connect(zeromq_req_source_0_0, 0, blocks_throttle_0_0, 0);
    tb->connect(blocks_throttle_0_0,   0, channel_model_0_0,   0);
    tb->connect(channel_model_0_0,     0, fading_block_ul,   0);
    tb->connect(fading_block_ul,       0, blocks_delay_0_0,    0);
    tb->connect(blocks_delay_0_0,      0, zeromq_rep_sink_0_0, 0);
    // ==================================================
    // Setup Signal Handlers & Run
    // ==================================================
    std::signal(SIGINT, sig_handler);
    std::signal(SIGTERM, sig_handler);

    std::cout << "Starting GEO NTN Channel Emulator...\n";
    tb->start();
    tb->wait();

    return 0;
}