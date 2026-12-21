#!/bin/bash
# L1 host: (re)start cuphycontroller_scf with cuphycontroller_OAI_SPARK.yaml in $CUBB_CONTAINER, wait for "L1 is ready"
. $(dirname $(readlink -f $0))/env.sh
L=/var/log/aerial/phy.log
# tick_generator_mode 1 sleeps to each slot: keep the timer thread's hrtimers on its own (nohz_full) core, else they
# move to the housekeeping cores and some ticks arrive 0.1-4 ms late. Not persistent.
sudo sysctl -qw kernel.timer_migration=0
sudo pkill -INT -x nr-softmodem
sudo docker exec $CUBB_CONTAINER pkill -INT -f cuphycontroller_scf
for i in $(seq 1 30); do sudo docker exec $CUBB_CONTAINER pgrep -f cuphycontroller_scf >/dev/null || break; sleep 1; done
sudo rm -f $L
sudo docker exec -d -e CUBB_PDSCH_LBRM_MAX_LAYERS=${LBRM_MAX_LAYERS:-1} $CUBB_CONTAINER bash -c "cd /opt/nvidia/cuBB && ./run_l1.sh OAI_SPARK > $L 2>&1"
for i in $(seq 1 40); do sudo grep -a -q "L1 is ready" $L 2>/dev/null && { echo "L1 is ready (log $L)"; exit 0; }; sleep 3; done
echo "cuBB not ready, see $L"; exit 1
