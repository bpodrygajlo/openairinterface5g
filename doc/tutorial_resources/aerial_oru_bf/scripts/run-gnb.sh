#!/bin/bash
# L1 host: OAI gNB (nfapi AERIAL) after run-cubb.sh. $1: run name (log in /tmp/aerial-bf/<run>/gnb.log)
. $(dirname $(readlink -f $0))/env.sh
R=/tmp/aerial-bf/${1:-gnb}; mkdir -p $R; cd $R
sudo pkill -INT -x nr-softmodem; sleep 2
sudo taskset -c $GNB_CORES $GNB_BUILD/nr-softmodem -O $KIT/conf/gnb.sa.band77.106prb.aerial.bf.conf > gnb.log 2>&1 &
echo "log: $R/gnb.log"
