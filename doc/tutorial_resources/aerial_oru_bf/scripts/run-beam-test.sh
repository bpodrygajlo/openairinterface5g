#!/bin/bash
# O-RU host: run-beam-test.sh RUN NUES [SECONDS] [CHANNEL]   (SECONDS >= 90 with TRAFFIC)
# cuBB + gNB on the L1 host, 32T32R nr-oru + NUES FD-UEs (2T2R) here; logs in /tmp/aerial-bf/RUN.
# TRAFFIC=<Mbps>: DL UDP iperf per UE from the ext-dn container once all PDU sessions are up.
. $(dirname $(readlink -f $0))/env.sh
set -u
RUN=$1; N=$2; T=${3:-60}; CHAN=${4:-CDL-D}
$KIT/scripts/stop.sh >/dev/null 2>&1
ssh $L1_SSH "$L1_KIT/scripts/run-cubb.sh >/dev/null && $L1_KIT/scripts/run-gnb.sh $RUN >/dev/null" || exit 1
sleep 20
R=/tmp/aerial-bf/$RUN; mkdir -p $R; cd $R
sudo rm -f /dev/shm/oaioru*
sudo taskset -c $ORU_CORES $ORU_BUILD/nr-oru -O $KIT/conf/ru.band77.106prb.32t32r.aerial.bf.conf \
  --ORUs.[0].ue_south.fd_channel oaioru --ORUs.[0].ue_south.num_ues $N --ORUs.[0].ue_south.ue_nb_rx 2 \
  --ORUs.[0].ue_south.ue_nb_tx 2 --ORUs.[0].ue_south.channel_model $CHAN --ORUs.[0].ue_south.txru_rows 4 --ORUs.[0].ue_south.txru_cross_pol 1 > oru.log 2>&1 &
sleep 5
sudo taskset -c $ORU_CORES $ORU_BUILD/nr-uesoftmodem -O $KIT/conf/nrue.uicc.16.yaml -r 106 --numerology 1 --band 77 \
  -C 4049760000 --ssb 516 --num-ues $N --ue-fd --ue-fd-attach oaioru --ue-rxgain 0 --ue-nb-ant-rx 2 --ue-nb-ant-tx 2 \
  --log_config.global_log_options level,nocolor,time > ue.log 2>&1 &
if [ -n "${TRAFFIC:-}" ]; then
  for i in $(seq 1 100); do [ $(grep -a -c 'PDU Session Establishment Accept' ue.log) -ge $N ] && break; sleep 1; done
  sleep 10
  docker exec rfsim5g-oai-ext-dn pkill iperf3
  for u in $(seq 1 $N); do docker exec -d rfsim5g-oai-ext-dn sh -c "iperf3 -s -p $((5200+u)) > /tmp/iperf-s$u.log 2>&1"; done
  # wait until every server listens
  for i in $(seq 1 20); do
    [ $(docker exec rfsim5g-oai-ext-dn ss -Hltn | grep -c -E ':52[0-9]{2} ') -ge $N ] && break; sleep 0.5
  done
  CLIENTS=()
  for u in $(seq 1 $N); do
    ip=$(ip -4 -o addr show oaitun_ue$u 2>/dev/null | awk '{print $4}' | cut -d/ -f1)
    [ -z "$ip" ] && { echo "no TUN for UE $u" > iperf$u.log; continue; }
    # wait until the UE reaches the ext-dn, then retry the control connection for up to 30 s
    (for k in $(seq 1 30); do ping -c1 -W1 -I $ip 192.168.102.135 >/dev/null && break; done
     for k in $(seq 1 10); do timeout $((T-50)) iperf3 -c 192.168.102.135 -p $((5200+u)) -B $ip -R -u -b ${TRAFFIC}M -t $((T-60)) -l 1000 --forceflush > iperf$u.log 2>&1 && break; sleep 3; done) &
    CLIENTS+=($!)
  done
  sleep $((T-25))
  docker exec rfsim5g-oai-ext-dn pkill iperf3
  [ ${#CLIENTS[@]} -gt 0 ] && wait ${CLIENTS[@]}
  for u in $(seq 1 $N); do docker exec rfsim5g-oai-ext-dn cat /tmp/iperf-s$u.log > iperf-server$u.log 2>&1; done
  for u in $(seq 1 $N); do echo "UE$u: $(grep -a receiver iperf$u.log | tail -1 | sed -E 's/ +/ /g')"; done
else
  sleep $T
fi
grep -a "AoD" oru.log | sed -E 's/.*UE ([0-9]+):.*AoD (-?[0-9]+).*/UE \1 AoD \2/'
echo "PDU sessions: $(grep -a -c 'PDU Session Establishment Accept' ue.log), RAR failures: $(grep -a -c 'reception failed' ue.log)"
ssh $L1_SSH "L=/tmp/aerial-bf/$RUN/gnb.log; echo gNB alive \$(pgrep -c nr-softmodem); echo beam switches \$(grep -a -c 'Switching to beam' \$L); grep -a -A3 'UE RNTI' \$L | tail -n $((4*N)) | grep -E 'CSI|dlsch|ulsch' | sed -E 's/pucch0_DTX.*BLER/BLER/; s/ulsch_DTX.*BLER/BLER/; s/\(Qm.*//'"
