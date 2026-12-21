#!/bin/bash
# L1 host: PTP client on $L1_FH_IF, the system clock follows the PHC as TAI (-O 0, as cuBB expects)
. $(dirname $(readlink -f $0))/env.sh
D=$(dirname $(readlink -f $0))
sudo pkill -x ptp4l; sudo pkill -x phc2sys
sudo timedatectl set-ntp false
sudo ethtool --set-priv-flags $L1_FH_IF tx_port_ts on
sudo ethtool -A $L1_FH_IF rx off tx off
sudo nohup ptp4l -f $D/ptp-client.conf -i $L1_FH_IF -m > /tmp/ptp4l.log 2>&1 &
sleep 5
sudo nohup phc2sys -s $L1_FH_IF -c CLOCK_REALTIME -n 24 -O 0 -R 256 -u 256 -m > /tmp/phc2sys.log 2>&1 &
