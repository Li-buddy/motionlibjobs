#!/bin/bash

# 1. Copy this file via MobaTerm into your /var/tmp folder
# 2. Set it's attributes to executable
# 3. Go to the console into you linux build folder (e.g. /var/tmp/e478583f-2777-783a-afb8-70b47aa1f5d7)
# 4. Run '../profile.sh'  (you may add a test name or '-group <testgroup>' as parameters)
# 5. A file /var/tmp/*** is generated --> valgrind results





# set option: exit immediately if a command exits with a non-zero status.
set -e

echo ARG 1=$1
echo ARG 2=$2

# -------------------------------------------------------------------------------------------------
# prepare Test
# -------------------------------------------------------------------------------------------------

echo --------------------- Prepare Test ------------------------------
HOME_DIR=$(realpath ./../..)
echo HOME_DIR=$HOME_DIR

GENERATED_DIR=$HOME_DIR/private/generated
cd $GENERATED_DIR

DEST_DIR=$GENERATED_DIR/profile
echo DEST_DIR=$DEST_DIR
mkdir -p $DEST_DIR

cd ./test/$1/debug/

export LD_LIBRARY_PATH=$(realpath .)
echo $LD_LIBRARY_PATH

echo valgrind --tool=callgrind --callgrind-out-file=$DEST_DIR/profile.callgrind ./$2 ${@:3}
valgrind --tool=callgrind --callgrind-out-file=$DEST_DIR/profile.callgrind ./$2 ${@:3}

echo -e "\n\nCreate profile image..."
chmod +x $HOME_DIR/private/tool/gprof2dot.py
$HOME_DIR/private/tool/gprof2dot.py -f callgrind $DEST_DIR/profile.callgrind -s --skew=0.01 | dot -Tpng -o $DEST_DIR/profile.png

cp $HOME_DIR/private/tool/templates/profile* $DEST_DIR/.
echo -e "\n\n"

echo All done!
exit 0