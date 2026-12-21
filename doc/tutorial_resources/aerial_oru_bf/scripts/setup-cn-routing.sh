#!/bin/bash
# O-RU host: route the gNB on the L1 host to the 5GC containers (ci-scripts/yaml_files/sa_fhi_7.2_oaioru_1x1_gnb/cn.yml)
# $1: this host's address on $CN_IF, as seen from the L1 host. Not persistent.
. $(dirname $(readlink -f $0))/env.sh
GW=${1:?usage: $0 <O-RU host address towards the L1 host>}
for n in 192.168.101.128/26 192.168.102.128/26; do
  sudo iptables -t raw -C PREROUTING -i $CN_IF -d $n -j ACCEPT 2>/dev/null || sudo iptables -t raw -I PREROUTING -i $CN_IF -d $n -j ACCEPT
  ssh $L1_SSH "sudo ip route replace $n via $GW"
done
for br in rfsim5g-public rfsim5g-traffic; do
  sudo iptables -C DOCKER-USER -i $CN_IF -o $br -j ACCEPT 2>/dev/null || sudo iptables -I DOCKER-USER -i $CN_IF -o $br -j ACCEPT
  sudo iptables -C DOCKER-USER -i $br -o $CN_IF -j ACCEPT 2>/dev/null || sudo iptables -I DOCKER-USER -i $br -o $CN_IF -j ACCEPT
done
ssh $L1_SSH 'ping -c1 -W2 192.168.101.132 | tail -1'
