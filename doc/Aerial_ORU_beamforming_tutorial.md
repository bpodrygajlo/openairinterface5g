# Concurrent beamforming: Aerial cuPHY + OAI L2 with OAI nr-oru and FD-UEs

This tutorial reproduces a two-beams-per-slot beamforming test without radio hardware:

- **L1 host**: NVIDIA Aerial cuBB (cuPHY L1) in its container, with the OAI gNB as L2 (`nfapi = "AERIAL"`).
- **O-RU host**: OAI `nr-oru` as a 32T32R O-RU over O-RAN 7.2 fronthaul, with frequency-domain UEs (FD-UEs, 2T2R
  each) attached to it through a CDL-D channel; the 5GC runs in containers on the same host.

The two hosts are connected by one Ethernet link for the fronthaul (PTP + C/U-plane) and one IP link for NG.

All files referenced below are in [tutorial_resources/aerial_oru_bf](./tutorial_resources/aerial_oru_bf):

| Path | Content |
|------|---------|
| `cubb/000*.patch` | cuBB 26.2.1 fixes needed for this test (see [cuBB patches](#cubb-patches)) |
| `cubb/cuphycontroller_OAI_SPARK.yaml`, `cubb/l2_adapter_config_OAI_SPARK.yaml` | cuBB configuration |
| `conf/gnb.sa.band77.106prb.aerial.bf.conf` | gNB (L2) |
| `conf/ru.band77.106prb.32t32r.aerial.bf.conf` | nr-oru: 4 fronthaul streams, 4-beam codebook on 32 TXRUs |
| `conf/nrue.uicc.16.yaml` | UE credentials, matching the 5GC database |
| `scripts/` | host setup and test scripts; host-specific values in `scripts/env.sh` |

## Reference setup

| | L1 host | O-RU host |
|---|---|---|
| Machine | NVIDIA DGX Spark (GB10, aarch64) | AMD Ryzen 9 9955HX |
| NIC | ConnectX-7 (on-board), FW 28.45.4028 | Intel X710, i40e, FW 9.20 |
| OS / kernel | Ubuntu, 6.17.0-1008-nvidia, Secure Boot on | Ubuntu, 7.0.0 |
| Software | cuBB 26.2.1 (git tag `26.2.1`), image `nvcr.io/nvidia/aerial/aerial-cuda-accelerated-ran:26-2-cubb`, GPU driver 580.126.09, CUDA 13.3 | DPDK 22.11, linuxptp 4.4 |
| OAI | this branch (develop 2026.w51), `./build_oai -w AERIAL --gNB` | this branch, `nr-oru` + `nr-uesoftmodem` |

The fronthaul is a 10G link: the Spark CX7 port 0 (`enp1s0f0np0`, PCI `0000:01:00.0`) to X710 port 1
(`enp5s0f1np1`), with a QSFP-to-SFP adapter. The NG link is a separate 1G link (10.0.8.1 on the Spark, 10.0.8.2
on the O-RU host).

The Aerial installation guide asks for a newer kernel, driver and CX7 firmware, and for Secure Boot off. None of
that is needed here because GPU communication goes through the CPU (`gpu_init_comms_via_cpu: 1`), so
`nvidia-peermem` and GPUDirect RDMA are not used.

## How the two concurrent beams are carried

- The gNB uses `bf_method = "predefined"` with `beams_per_period = 2`: two beam IDs per slot, sent in the C-plane
  `beamId` straight to the O-RU codebook (4 beams, SSB i on beam i).
- cuBB sees 4 DL TXRUs (`Aerial.num_tx_ant = 4`). A UE scheduled on the first beam of the slot gets its PDSCH on
  DMRS CDM group 0 (ports 0-1, eAxC 0-1), and one on the second beam gets CDM group 1 (ports 2-3, eAxC 2-3). Every
  DCI 1_1 PDSCH declares both CDM groups without data, so two UEs on different beams can share RBs.
- Common channels (SSB, PDCCH, CSI-RS) use eAxC 0-1. UL uses 2 streams (eAxC 0-1) that the beams share.
- nr-oru applies a per-stream codebook: streams 0 and 2 drive TXRU rows 0-1, streams 1 and 3 drive rows 2-3.
  Beam b is a horizontal DFT beam with sin(az) = (2b - 3) / 4, i.e. about -49, -15, 15 and 49 degrees.
- The FD-UE channel models the TXRUs cross-polarized (`ue_south.txru_cross_pol`): rows 0-1 at +45 degrees, rows
  2-3 at -45 degrees on the same positions, the UE antennas at 0 and 90 degrees. The two ports of a beam go out
  on the two polarizations, as the gNB's 2-port codebook (`pdsch_AntennaPorts_XP = 2`) assumes.

At most 2 concurrent beams of 2 ports each, since cuBB has 4 DL TXRUs. The configuration is rank 1
(`maxMIMO_layers = 1`). For rank 2, set `maxMIMO_layers = 2` in the gNB configuration and `LBRM_MAX_LAYERS=2`
for `scripts/run-cubb.sh`. A rank-2 UE alone reaches MCS 28. With 4 rank-2 UEs, 4 layers share PRBs in more
than 90% of the slots, but the UEs' CSI does not see the other beam: about 15% of the first transmissions fail
and the MCS stays low.

## L1 host

### Kernel and NIC

Kernel command line, in addition to the distribution defaults (example for the 20-core GB10, which isolates
cores 4-19):

```
pci=realloc=off tsc=reliable processor.max_cstate=0 audit=0 idle=poll rcu_nocb_poll nosoftlockup
irqaffinity=0-3 isolcpus=managed_irq,domain,4-19 nohz_full=4-19 rcu_nocbs=4-19 preempt=none
hugepagesz=1G hugepages=32 hugepagesz=2M hugepages=0 default_hugepagesz=1G
```

With `isolcpus=domain` the scheduler does not balance load between isolated cores. Pin long builds (`taskset`),
or they run on a single core.

ConnectX-7 firmware options (`mstconfig -d 01:00.0 set ...`, then a cold reboot):

```
FLEX_PARSER_PROFILE_ENABLE=4 PROG_PARSE_GRAPH=1 ACCURATE_TX_SCHEDULER=1 REAL_TIME_CLOCK_ENABLE=1 CQE_COMPRESSION=1
```

### cuBB

```bash
sudo apt-get install -y git-lfs
git clone --branch 26.2.1 --recurse-submodules https://github.com/NVIDIA/aerial-cuda-accelerated-ran.git cubb-26.2.1
cd cubb-26.2.1 && git lfs install --local && git lfs pull
KIT=~/openairinterface5g/doc/tutorial_resources/aerial_oru_bf
git apply $KIT/cubb/000*.patch
cp $KIT/cubb/*_OAI_SPARK.yaml cuPHY-CP/cuphycontroller/config/
# gdrcopy is not used (no GPUDirect): skip the gdrdrv check; answer y when asked
sudo AERIAL_CHECK_GDRDRV=0 USER=$USER ./cuPHY-CP/container/run_aerial.sh -d
sudo docker exec c_aerial_$USER bash -c "cd /opt/nvidia/cuBB && \
  ./testBenches/phase4_test_scripts/build_aerial_sdk.sh --preset 10_04 -- -DENABLE_CONFORMANCE_TM_PDSCH_PDCCH=OFF"
```

The container mounts the checkout at `/opt/nvidia/cuBB`. To rebuild after changing a patch:
`sudo docker exec c_aerial_$USER bash -c "cd /opt/nvidia/cuBB/build.aarch64 && ninja cuphycontroller_scf"`.

#### cuBB patches

| Patch | Problem in 26.2.1 | Upstream |
|-------|------------------|----------|
| `0001-cuphydriver-cplane-port-sections.patch` | Non-mMIMO C-plane: one message per symbol carries all PDSCH sections, with the eAxC of the first PDSCH only, so the second beam's sections go out on the wrong eAxC | [#90](https://github.com/NVIDIA/aerial-cuda-accelerated-ran/issues/90) |
| `0002-cuphy-pti-secure-boot.patch` | Under Secure Boot (kernel lockdown) the NIC BAR0 mmap for PTI is refused and cuphycontroller exits. The patch makes it non-fatal (PTI is only used for a timing log) | [#89](https://github.com/NVIDIA/aerial-cuda-accelerated-ran/issues/89) |
| `0003-l2adapter-ue-group-beams.patch` | Two rank-1 UEs on the same PRBs but different beams join one UE group, and the group keeps only the first UE's beam: the second UE's ports go out on the wrong beam | not reported |
| `0004-l2adapter-lbrm-max-layers.patch` | LBRM uses `min(nTxAnt, 4)` = 4 layers, the UE uses `maxMIMO-Layers` (1). With large TBs the circular buffer differs and retransmissions with rv != 0 fail. The patch reads the layer count from `CUBB_PDSCH_LBRM_MAX_LAYERS`, which `scripts/run-cubb.sh` sets from `LBRM_MAX_LAYERS` | not reported; the OAI L2 does not send the LBRM TB size to cuBB either |

#### cuBB configuration

`cuphycontroller_OAI_SPARK.yaml` is derived from `cuphycontroller_P5G_WNC_DGX.yaml`, and its header lists the
changes. Adapt these values to your setup:

- the cell: `nic`, `dst_mac_addr` (the O-RU VF MAC), `vlan`, `pcp`;
- the cores: `workers_ul`, `workers_dl`, `dpdk_thread`, `low_priority_core`;
- in `l2_adapter_config_OAI_SPARK.yaml`, `timer_thread_config` and `message_thread_config`.

Constraints that apply to any setup:

- `enable_beam_forming: 1` in the L2 adapter config. Without it every C-plane section has `beamId` 0.
- `ru_type: 3`. With `ru_type: 1`, cuBB sends a single full-slot section and no beams.
- `eAxC_id_pdsch` lists 4 eAxC; the other DL/UL channels list 2.
- `enable_srs: 0` when the NIC has no eCPRI flex parser (CX7 FW 28.45). cuBB then steers UL by MAC and full VLAN
  TCI, so the O-RU must send PCP 7. `scripts/setup-oru-vf.sh` sets this on the VF.
- `mMIMO_enable: 0`. mMIMO with `gpu_init_comms_via_cpu: 1` crashes in `aerial_fh::GpuComm::send`.
- `tick_generator_mode: 1`, with `kernel.timer_migration=0` (set by `scripts/run-cubb.sh`), so that the timer
  thread's hrtimers stay on its isolated core. Otherwise some slot ticks arrive 0.1 to 4 ms late.

### nvIPC and the OAI gNB

```bash
sudo docker exec c_aerial_$USER bash -c "cd /opt/nvidia/cuBB/cuPHY-CP/gt_common_libs && ./pack_nvipc.sh"
tar xzf cubb-26.2.1/cuPHY-CP/gt_common_libs/nvipc_src.*.tar.gz && cd nvipc_src.*/ && mkdir build && cd build
sudo apt-get install -y libpcap-dev libcunit1-dev libnuma-dev
cmake .. -DNVIPC_DPDK_ENABLE=OFF -DNVIPC_DOCA_ENABLE=OFF -DNVIPC_CUDA_ENABLE=OFF -DENABLE_SLT_RSP=ON
make -j && sudo make install && sudo ldconfig
cd ~/openairinterface5g/cmake_targets && ./build_oai -I -w AERIAL --gNB --ninja
```

In `conf/gnb.sa.band77.106prb.aerial.bf.conf`, set `amf_ip_address` and `NETWORK_INTERFACES` to your NG addresses.

## O-RU host

Build `nr-oru` and `nr-uesoftmodem` from the same tree (DPDK 22.11 or newer; see
[ORAN_FHI7.2_ORU_Tutorial.md](./ORAN_FHI7.2_ORU_Tutorial.md)):

```bash
mkdir -p build && cd build
cmake .. -GNinja -DCMAKE_BUILD_TYPE=RelWithDebInfo -DOAI_RU_FRONTHAUL=ON
ninja nr-oru nr-uesoftmodem params_libconfig ldpc
```

Use 1G hugepages, and isolate the nr-oru DPDK cores (`fronthaul.rx_core` and `north_cores` in the RU conf, 15
and 31 in the reference setup). `ORU_CORES` in `scripts/env.sh` must leave them out.

In `conf/ru.band77.106prb.32t32r.aerial.bf.conf`, set:

- `fronthaul.dpdk_devices`: the VF printed by `scripts/setup-oru-vf.sh`;
- `fronthaul.du_mac_addr`: the L1 host fronthaul port MAC. cuBB uses the NIC MAC when `src_mac_addr` is all zeros.

`clock_timebase = "tai"` assumes that the L1 host system clock follows the PHC as TAI, which is what
`scripts/start-ptp-client.sh` sets up.

5GC (OAI CN 5G v2.2.2, subscribers 208990100001100 to ...115 as in `conf/nrue.uicc.16.yaml`):

```bash
docker compose -f ci-scripts/yaml_files/sa_fhi_7.2_oaioru_1x1_gnb/cn.yml up -d
```

## Running

1. Clone this tree on both hosts. On each one, write the host-specific values (see `scripts/env.sh`) to
   `scripts/env.local`, which is not tracked. Example for the reference setup:

   ```bash
   # O-RU host
   ORU_BUILD=$HOME/openairinterface5g/build; L1_KIT=openairinterface5g/doc/tutorial_resources/aerial_oru_bf
   # L1 host
   GNB_BUILD=$HOME/openairinterface5g/cmake_targets/ran_build/build
   ```

   `run-beam-test.sh` starts cuBB and the gNB over ssh, so the O-RU host needs passwordless ssh and sudo on the L1
   host.

2. Do the per-boot setup. On the O-RU host:

   ```bash
   cd doc/tutorial_resources/aerial_oru_bf/scripts
   ./setup-oru-vf.sh
   ./start-ptp-gm.sh
   ```

   On the L1 host:

   ```bash
   ./start-ptp-client.sh   # wait until /tmp/phc2sys.log shows rms below ~50 ns
   ```

   Then, on the O-RU host, pass this host's NG address as seen from the L1 host:

   ```bash
   ./setup-cn-routing.sh 10.0.8.2
   ```

3. Run the test on the O-RU host: 2 UEs, 120 s, 40 Mb/s DL UDP per UE.

   ```bash
   TRAFFIC=40 ./run-beam-test.sh run1 2 120
   ```

   Logs go to `/tmp/aerial-bf/run1` on both hosts (`gnb.log` on the L1 host; `oru.log`, `ue.log` and the iperf
   logs on the O-RU host). The cuBB log is `/var/log/aerial/phy.log`. `./stop.sh` stops everything.

Expected output. The UEs are at angles of departure -49 and 56 degrees, so they camp on beams 0 and 3 and share
RBs on separate beams:

```
UE1: [ 5] 0.00-60.00 sec 256 MBytes 35.8 Mbits/sec 0.225 ms 105/268331 (0.039%) receiver
UE2: [ 5] 0.00-60.00 sec 253 MBytes 35.4 Mbits/sec 0.365 ms 105/265813 (0.04%) receiver
UE 0 AoD -49
UE 1 AoD 56
PDU sessions: 2, RAR failures: 0
gNB alive 2
beam switches 2
UE 1fc6: CSI [CQI 15 RI 1 PMI (0,3)]
UE 1fc6: dlsch_rounds 89912/6303/1125/19, dlsch_errors 0, BLER 0.14993 MCS (0) 15
UE 1fc6: ulsch_rounds 2117/0/0/0, ulsch_errors 0, BLER 0.00000 MCS (0) 9
UE 455b: CSI [CQI 15 RI 1 PMI (0,3)]
UE 455b: dlsch_rounds 91572/5831/1041/27, dlsch_errors 0, BLER 0.00076 MCS (0) 16
UE 455b: ulsch_rounds 2108/0/0/0, ulsch_errors 0, BLER 0.00000 MCS (0) 9
```

With `./run-beam-test.sh run1 4 120`, two more UEs attach (AoD 40 and 25 degrees, beams 3 and 2). In the O-RU
capture, two beams then share PRBs in about 80% of the slots, and about 0.3% of the fourth transmissions fail.

A RAR failure is normal: when UEs send PRACH in the same occasion, the RAR answers only one preamble, and the
others retry.

## Known issues

- The O-RU host must not run other heavy work. nr-oru with the FD-UEs uses about 4 cores, and contention makes
  UL packets reach cuBB late.
- With 4 UEs and traffic, the iperf clients often stop after about 20 s and the retries are refused, although the
  DL data reached the UEs. The server logs are saved as `iperf-server<N>.log` in the run directory.
- At rank 2 with concurrent beams, the MCS stays low (see
  [How the two concurrent beams are carried](#how-the-two-concurrent-beams-are-carried)).
- No SRS (see [cuBB configuration](#cubb-configuration)), so no SRS-based beam management.
