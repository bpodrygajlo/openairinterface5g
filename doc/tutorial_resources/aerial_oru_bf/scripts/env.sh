# Host-specific settings for the scripts in this directory. Override any of them in the environment.
# Two hosts: the L1 host runs cuBB (container) + OAI gNB (L2), the O-RU host runs nr-oru, the FD-UEs and the 5GC.

KIT=$(readlink -f $(dirname ${BASH_SOURCE[0]})/..)
# per-host overrides, not tracked
[ -f $KIT/scripts/env.local ] && . $KIT/scripts/env.local

# L1 host (DGX Spark in the reference setup)
L1_SSH=${L1_SSH:-10.0.8.1}                         # ssh target of the L1 host, from the O-RU host
L1_KIT=${L1_KIT:-openairinterface5g/doc/tutorial_resources/aerial_oru_bf}  # this kit on the L1 host, relative to ~
L1_FH_IF=${L1_FH_IF:-enp1s0f0np0}                  # CX7 port of the fronthaul (cuBB nic 0000:01:00.0)
CUBB_CONTAINER=${CUBB_CONTAINER:-c_aerial_$USER}   # created by cuBB's run_aerial.sh
GNB_BUILD=${GNB_BUILD:-$HOME/openairinterface5g/cmake_targets/ran_build/build}
GNB_CORES=${GNB_CORES:-17-19}
LBRM_MAX_LAYERS=${LBRM_MAX_LAYERS:-1}             # = maxMIMO_layers in the gNB conf (patch 0004)

# O-RU host
ORU_PF=${ORU_PF:-enp5s0f1np1}                      # NIC port facing the L1 host's fronthaul port
ORU_MAC=${ORU_MAC:-00:11:22:33:64:66}              # = cuBB cell dst_mac_addr
ORU_VLAN=${ORU_VLAN:-3}                            # = cuBB cell vlan
ORU_PCP=${ORU_PCP:-7}                              # = cuBB cell pcp
ORU_BUILD=${ORU_BUILD:-$HOME/openairinterface5g/build}  # nr-oru + nr-uesoftmodem
ORU_CORES=${ORU_CORES:-0-13,16-29}                 # leave the nr-oru DPDK cores (rx_core, north_cores) out
CN_IF=${CN_IF:-enp4s0}                             # O-RU host interface towards the L1 host (NG)
