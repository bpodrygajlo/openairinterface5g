#!/bin/bash
# O-RU host: stop the FD-UEs, nr-oru, and the gNB + cuBB on the L1 host
. $(dirname $(readlink -f $0))/env.sh
sudo pkill -INT -x nr-uesoftmodem; sudo pkill -INT -x nr-oru; sleep 4
sudo pkill -9 -x nr-uesoftmodem; sudo pkill -9 -x nr-oru
ssh $L1_SSH ". $L1_KIT/scripts/env.sh; sudo pkill -INT -x nr-softmodem; sudo docker exec \$CUBB_CONTAINER pkill -INT -f cuphycontroller_scf"; true
