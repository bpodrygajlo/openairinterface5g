#!/bin/bash
# O-RU host: one VF on $ORU_PF for nr-oru, bound to vfio-pci.
# The VF tags PCP $ORU_PCP: without an eCPRI flex parser (CX7 FW 28.45) cuBB steers UL by MAC + full VLAN TCI.
. $(dirname $(readlink -f $0))/env.sh
set -ex
PCI=$(basename $(readlink -f /sys/class/net/$ORU_PF/device))
echo 0 | sudo tee /sys/bus/pci/devices/$PCI/sriov_numvfs
echo 1 | sudo tee /sys/bus/pci/devices/$PCI/sriov_numvfs
sudo ip link set $ORU_PF mtu 9216
sudo ip link set $ORU_PF vf 0 mac $ORU_MAC vlan $ORU_VLAN qos $ORU_PCP spoofchk off trust on mtu 9216
sleep 1
VF=$(basename $(readlink -f /sys/bus/pci/devices/$PCI/virtfn0))
sudo modprobe vfio-pci
sudo dpdk-devbind.py --bind vfio-pci $VF
echo "O-RU VF $VF: set it as fronthaul.dpdk_devices in the RU conf"
