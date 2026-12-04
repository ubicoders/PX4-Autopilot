#!/bin/bash
# Generate the Python MAVLink module for the ubicoders_msgs dialect.
# Reads  ../src/modules/mavlink/dialects/ubicoders_msgs.xml (the same XML the firmware uses)
# Writes ubicoders_msgs.py in this folder (ask_prime.py imports it).
# Needs pymavlink (pip3 install -r requirements.txt) and the mavlink submodule of the PX4 tree.
set -e
cd "$(dirname "$0")"
python3 -m pymavlink.tools.mavgen --lang Python3 --wire-protocol 2.0 \
	--output ubicoders_msgs.py \
	../src/modules/mavlink/dialects/ubicoders_msgs.xml
echo "wrote $(pwd)/ubicoders_msgs.py"
