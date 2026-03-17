# Time Advance & Doppler
This branch builds on top of the HARQ branch and extends the gNB to support **NTN operation in both GEO and LEO scenarios**.

While GEO operation is already supported in the open-source srsRAN implementation, this branch introduces additional functionality required to handle **LEO satellites**, where satellite motion must be explicitly tracked and reflected in system information updates.

The gNB has been extended to support both **transparent** and **regenerative payload** configurations. The effective behavior depends on the selected channel model.

According to 3GPP specifications, most NTN-specific behavior related to **Timing Advance and Doppler compensation** is implemented at the UE side. The gNB is **not responsible for applying Timing Advance**. Instead, its primary responsibility in NTN operation is to **provide accurate and time-varying satellite state information to UEs**.

This is achieved by periodically updating **SIB19** with refreshed satellite ephemeris (position and velocity). Supporting dynamic SIB19 updates for moving satellites is the core contribution of this branch on the gNB side and was not previously available, as only static GEO cases were handled.

### SIB19 Refresh Mechanism

The gNB periodically refreshes SIB19 to reflect satellite motion and provide up-to-date ephemeris information to the UE.

#### Configuration Control

SIB19 refresh behavior is controlled via gNB configuration parameters:

```yaml
enable_sib19_refresh       = true
sib19_refresh_period_ms    = <value>
```
### Gateway Location and TA_common Auto-Generation

For **transparent (bent-pipe) NTN deployments**, the gNB is located on the ground and communicates with UEs via a satellite relay. In this case, the **feeder-link delay** between the gateway and the satellite is **common to all UEs** and must be accounted for in the Timing Advance provided to the UE.

To support this, a **gateway location** configuration has been introduced. When provided, the gNB automatically computes the **common feeder-link delay (`TA_common`)** and its associated drift based on the gateway–satellite geometry.

#### Purpose

- Enable automatic computation of `TA_common` and its drift for transparent NTN
- Ensure UEs can correctly pre-compensate timing using SIB19
- Avoid manual configuration of common delay values for moving satellites

Without a configured gateway location, the gNB cannot derive the feeder-link delay from ephemeris data and `TA_common` must be provided explicitly.

---

### Configuration

```yaml
gateway_location:   # Geodetic coordinates of the ground gateway
  latitude:   -53.0
  longitude:  147.0
  altitude:   2000   # meters
```
Finally, a class diagram summarizing the main gNB-side NTN modifications is shown below:

![gNB Timing Advance and SIB19 handling](gnbTA.png)



## LIMITATION
- Currently Doppler Compensation for DL and for feeder link which the network is repsonsible for is not included in this branch. As a result a UE might not be able to attach under high velocity scenarios.
* Harq branch is included



commands
```
sudo /home/george/Desktop/6G_RAN-time_advance_doppler/build/apps/gnb/gnb -c /home/george/Desktop/6G_RAN-time_advance_doppler/gnb_zmq_ntinos.yaml \
  -c /home/george/Desktop/6G_RAN-time_advance_doppler/geo_ntn.yml


sudo /home/george/Desktop/6G_UE-time_advance_doppler/build/srsue/src/srsue /home/george/Desktop/6G_RAN-time_advance_doppler/ue_zmq_geo.conf

and for the channel emulator we compile and run the following:
```
g++ -std=c++17 geo_ntn_channel_emulator.cpp -o geo_ntn_channel_emulator -lgnuradio-runtime -lgnuradio-blocks -lgnuradio-zeromq -lgnuradio-channels -lboost_program_options -lfmt -lspdlog

./geo_ntn_channel_emulator --samp-rate=5.76e6 --channel-delay-us=124329  --path-loss-db 0 --doppler-hz 0 --snr-db 200
or better
./geo_ntn_channel_emulator --samp-rate 5.76e6 --channel-delay-us 124329 --path-loss-db 160 --doppler-hz 40000 --snr-db 10