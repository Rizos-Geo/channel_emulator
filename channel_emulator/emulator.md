# 16/3

## Configuring the GEO NTN Channel Emulator, using cpp instead of python
Added a new channel emulator written in C++ using GNU Radio blocks. 
This emulator allows for:
  -configurable channel delay,
  -path loss, 
  -Doppler shift 
  -noise amplitude
to simulate the conditions of a GEO satellite link. 
The emulator can be compiled and run independently to provide a realistic channel model for testing the gNB and UE implementations.

## Adding the ability to read the configuration files of ue and gnb
We need this , to get the channel delay and doppler shift values from the configuration files of the gNB and UE, 
so that we can use them in the channel emulator to simulate the correct conditions for the NTN link, and not add these by hand every time.

### Now we have made a folder for the channel emulator
Adding  
-the new cpp file for the channel emulator, and 
-the new cpp and header files for the ntn physics calculations, 
-and made a CMakefile to compile the channel emulator.
We calculate the channle parameteres inside the ntn_physics module, and then we use these parameters in the channel emulator to set the parametes according to the yaml files.
to run use the followiung commads:
```
./geo_ntn_channel_emulator --gnb-yaml ../../geo_ntn.yml --ue-ini ../../ue_zmq_geo.conf --noise-amp 1.98865e-06
```
# 17/3
## Adding path loss to the channel emulator
Added the path loss calculation to the channel emulator taking into consideration directional antenna gain, which is commonly used for satellite communication links.
The channel emulator now workd with path loss and delay and some noise, with upper limit of 2e-09.

## Adding fading to the channel emulator
Added a fading model to the channel emulator, its 2 classes, which for parameters K and rho, and the attenuation factor calculated from the path loss.
The fading model is based on the Rician distribution, which is commonly used to model fading in satellite communication links. 
The fading model is implemented as a custom GNU Radio block that can be easily integrated into the channel emulator flowgraph. 

The less K we have the more fading we have, and the less rho we have the more fading we have, and the more attenuation we have the more fading we have.
For now rho is set to 0.999 to have a very slow fading, and K is set to 10 to have a moderate fading, and the attenuation factor is calculated from the path loss.

## Parameters

- `--gnb-yaml <path>`: gNB YAML file used by `ntn_physics` to read satellite ECEF position.
- `--ue-ini <path>`: UE INI file used by `ntn_physics` to read UE position, NR band, and optional `rf.srate`.
- `--samp-rate <Hz>`: sample rate used for delay-to-samples and Doppler normalization (`doppler_hz / samp_rate`).
- `--channel-delay-us <us>`: manual propagation delay in microseconds. Converted to delay block samples.
- `--path-loss-dl-db <dB>`: manual downlink path loss. Converted to linear attenuation and applied in fading block.
- `--path-loss-ul-db <dB>`: manual uplink path loss. Converted to linear attenuation and applied in fading block.
- `--doppler-hz <Hz>`: Doppler frequency shift. Applied by GNU Radio `channel_model` as normalized offset.
- `--noise-amp <value>`: AWGN amplitude in GNU Radio `channel_model`.

Auto mode behavior:
- If both `--gnb-yaml` and `--ue-ini` are provided and parsed successfully, auto-calculated values override manual delay/path loss/sample-rate.

Current fixed fading settings in code:
- `rho = 0.95` (temporal correlation)
- `K = 10 dB` (Rician K-factor)

## Notes
For now it works with delay and noise , but adding path loss in GEO doesnt work.












### -Ignore- Old instructions for running the channel emulator with manual parameters (ignore if you want to use the new one with auto parameters)
commands
```
sudo /home/george/Desktop/6G_RAN-time_advance_doppler/build/apps/gnb/gnb -c /home/george/Desktop/6G_RAN-time_advance_doppler/gnb_zmq_ntinos.yaml \
  -c /home/george/Desktop/6G_RAN-time_advance_doppler/geo_ntn.yml


sudo /home/george/Desktop/6G_UE-time_advance_doppler/build/srsue/src/srsue /home/george/Desktop/6G_RAN-time_advance_doppler/ue_zmq_geo.conf

and for the channel emulator we compile and run the following:
```
g++ -std=c++17 geo_ntn_channel_emulator.cpp -o geo_ntn_channel_emulator -lgnuradio-runtime -lgnuradio-blocks -lgnuradio-zeromq -lgnuradio-channels -lboost_program_options -lfmt -lspdlog

./geo_ntn_channel_emulator_old --samp-rate=5.76e6 --channel-delay-us=124329  --path-loss-db 0 --doppler-hz 0 --snr-db 200
or better
./geo_ntn_channel_emulator_old --samp-rate 5.76e6 --channel-delay-us 124329 --path-loss-db 160 --doppler-hz 40000 --snr-db 10