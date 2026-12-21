#!/bin/bash
# O-RU host: PTP grandmaster on $ORU_PF, its PHC follows the system clock
. $(dirname $(readlink -f $0))/env.sh
D=$(dirname $(readlink -f $0))
sudo pkill -x ptp4l; sudo pkill -x phc2sys
sudo ethtool -A $ORU_PF rx off tx off 2>/dev/null
sudo nohup ptp4l -f $D/ptp-gm.conf -i $ORU_PF -m > /tmp/ptp4l.log 2>&1 &
sleep 2
sudo nohup phc2sys -s CLOCK_REALTIME -c $ORU_PF -O 0 -R 16 -m > /tmp/phc2sys.log 2>&1 &
