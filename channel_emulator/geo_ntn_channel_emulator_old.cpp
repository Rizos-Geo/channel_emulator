#include <gnuradio/top_block.h>
#include <gnuradio/blocks/delay.h>
#include <gnuradio/blocks/throttle.h>
#include <gnuradio/zeromq/req_source.h>
#include <gnuradio/zeromq/rep_sink.h>
#include <gnuradio/channels/channel_model.h> // <-- New Include for Physics!

#include <boost/program_options.hpp>
#include <csignal>
#include <iostream>
#include <complex>
#include <cmath>
#include <vector>

namespace po = boost::program_options;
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
    // Default parameters
    int channel_delay_us = 0;
    double samp_rate = 23.04e6;
    
    // New Physics Parameters
    double path_loss_db = 0.0;
    double doppler_hz = 0.0;
    double snr_db = 30.0; // Defaulting to clean signal

    // Argument parsing
    po::options_description desc("GEO NTN Channel Emulator Options");
    desc.add_options()
        ("help,h", "Print help messages")
        ("channel-delay-us,c", po::value<int>(&channel_delay_us)->default_value(0), "Set delay in microseconds")
        ("samp-rate,s", po::value<double>(&samp_rate)->default_value(5.76e6), "Set sample rate")
        ("path-loss-db,p", po::value<double>(&path_loss_db)->default_value(0.0), "Set Path Loss (dB)")
        ("doppler-hz,d", po::value<double>(&doppler_hz)->default_value(0.0), "Set Doppler Shift (Hz)")
        ("snr-db,n", po::value<double>(&snr_db)->default_value(30.0), "Set Signal-to-Noise Ratio (dB)");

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

    // ==================================================
    // Math Translations (Mirroring your srsRAN logic)
    // ==================================================
    int channel_delay_samples = static_cast<int>(samp_rate * 1e-6 * channel_delay_us);

    // 1. Path Loss -> Linear Taps
    float linear_attenuation = std::pow(10.0f, -path_loss_db / 20.0f);
    std::vector<std::complex<float>> taps = { std::complex<float>(linear_attenuation, 0.0f) };

    // 2. Doppler -> Normalized Frequency Offset
    float norm_doppler = doppler_hz / samp_rate;

    // 3. Noise -> Voltage Amplitude
    float snr_linear = std::pow(10.0f, snr_db / 10.0f);
    float noise_power = 1.0f / snr_linear;
    float noise_voltage = std::sqrt(noise_power / 2.0f);

    std::cout << "--- NTN Channel Emulator Config ---" << std::endl;
    std::cout << "Delay Samples: " << channel_delay_samples << std::endl;
    std::cout << "Attenuation (Linear): " << linear_attenuation << std::endl;
    std::cout << "Doppler Offset (Norm): " << norm_doppler << std::endl;
    std::cout << "Noise Voltage: " << noise_voltage << std::endl;
    std::cout << "-----------------------------------" << std::endl;

    tb = gr::make_top_block("GEO NTN Channel Emulator");
    size_t itemsize = sizeof(std::complex<float>);

    // ==================================================
    // Initialize Blocks
    // ==================================================
    auto zeromq_req_source_0   = gr::zeromq::req_source::make(itemsize, 1, (char*)"tcp://127.0.0.1:2000", 100, false, -1, false);
    auto zeromq_req_source_0_0 = gr::zeromq::req_source::make(itemsize, 1, (char*)"tcp://127.0.0.1:2101", 100, false, -1, false);

    auto blocks_throttle_0   = gr::blocks::throttle::make(itemsize, samp_rate, true);
    auto blocks_throttle_0_0 = gr::blocks::throttle::make(itemsize, samp_rate, true);

    // --- The New Physics Blocks ---
    // gr::channels::channel_model::make(noise_voltage, frequency_offset, epsilon(timing), taps)
    auto channel_model_0   = gr::channels::channel_model::make(noise_voltage, norm_doppler, 1.0, taps);
    auto channel_model_0_0 = gr::channels::channel_model::make(noise_voltage, norm_doppler, 1.0, taps);

    auto blocks_delay_0   = gr::blocks::delay::make(itemsize, channel_delay_samples);
    auto blocks_delay_0_0 = gr::blocks::delay::make(itemsize, channel_delay_samples);

    auto zeromq_rep_sink_0   = gr::zeromq::rep_sink::make(itemsize, 1, (char*)"tcp://127.0.0.1:2100", 100, false, -1, true);
    auto zeromq_rep_sink_0_0 = gr::zeromq::rep_sink::make(itemsize, 1, (char*)"tcp://127.0.0.1:2001", 100, false, -1, true);

    // ==================================================
    // Connections
    // ==================================================
    // Path 0: Source -> Throttle -> Channel Physics -> Delay -> Sink
    tb->connect(zeromq_req_source_0, 0, blocks_throttle_0, 0);
    tb->connect(blocks_throttle_0,   0, channel_model_0,   0);
    tb->connect(channel_model_0,     0, blocks_delay_0,    0);
    tb->connect(blocks_delay_0,      0, zeromq_rep_sink_0, 0);

    // Path 0_0
    tb->connect(zeromq_req_source_0_0, 0, blocks_throttle_0_0, 0);
    tb->connect(blocks_throttle_0_0,   0, channel_model_0_0,   0);
    tb->connect(channel_model_0_0,     0, blocks_delay_0_0,    0);
    tb->connect(blocks_delay_0_0,      0, zeromq_rep_sink_0_0, 0);

    // ==================================================
    // Run
    // ==================================================
    std::signal(SIGINT, sig_handler);
    std::signal(SIGTERM, sig_handler);

    tb->start();
    tb->wait();

    return 0;
}