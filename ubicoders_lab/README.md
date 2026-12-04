# LAB 5: is this number prime? Ask from Python over MAVLink

In LAB 4 the app counted by itself. Now a Python script asks the question.

1. The Python script sends a number in the MAVLink message `UBICODERS_PRIME_REQUEST`.
2. PX4's MAVLink receiver turns it into the uORB message `ubicoders_prime_request`.
3. The app wakes up, checks the number and publishes the answer on `ubicoders_prime`.
4. A MAVLink stream sends the answer back to Python as `UBICODERS_PRIME_RESULT`.

The app no longer counts. It runs only when a request arrives.

- Start branch: `ubicoders_v1.17.0_lab5_start` (the finished LAB 4 plus this file).
- Finished lab: `ubicoders_v1.17.0_lab5_solution`. Compare with it if you get stuck.

## What you will change

| Step | File | What you do |
|---|---|---|
| 5.1 | `msg/UbicodersPrimeRequest.msg` | new file: the request as a uORB message |
| 5.2 | `msg/CMakeLists.txt` | add one line |
| 5.3 | `src/modules/mavlink/dialects/ubicoders_msgs.xml` | new file: the two MAVLink messages |
| 5.4 | `src/modules/mavlink/CMakeLists.txt` | let the build use the dialect from step 5.3 |
| 5.5 | `boards/px4/<board>/default.px4board` | select the dialect in four board files |
| 5.6 | `src/modules/mavlink/mavlink_receiver.h` | declare the receive handler and the publication |
| 5.7 | `src/modules/mavlink/mavlink_receiver.cpp` | the receive handler |
| 5.8 | `src/modules/mavlink/streams/UBICODERS_PRIME_RESULT.hpp` | new file: the stream that sends the answer |
| 5.9 | `src/modules/mavlink/mavlink_messages.cpp` | register the stream |
| 5.10 | `src/modules/mavlink/mavlink_main.cpp` | turn the stream on |
| 5.11 | `src/modules/ubicoders/prime_app.hpp`, `prime_app.cpp` | answer requests instead of counting |
| 5.12 | `ubicoders_python_example/make_dialect.sh` | new file: make the Python dialect |
| 5.13 | `ubicoders_python_example/requirements.txt` | new file: Python packages |
| 5.14 | `ubicoders_python_example/ask_prime.py` | new file: the Python script |
| 5.15 | | build, flash and check |

All paths are relative to your `PX4-Autopilot` folder. Keep Unix line endings (LF) in every file.

## Step 0: get the start branch

```bash
# go to your PX4 folder
cd PX4-Autopilot
# download the lab branches from GitHub
git fetch origin
# switch to the start branch of this lab
git checkout ubicoders_v1.17.0_lab5_start
```

## Step 5.1: the request message

The MAVLink receiver hands the number to the app through this uORB topic.

Create `msg/UbicodersPrimeRequest.msg`:

```text
uint64 timestamp  # time since system start (microseconds)
int32 number
```

The topic name is `ubicoders_prime_request`, the struct is `ubicoders_prime_request_s`.

## Step 5.2: register the message

In `msg/CMakeLists.txt`, add `UbicodersPrimeRequest.msg` right after `UbicodersPrime.msg` (start the line with a tab):

```cmake
	UbicodersPrime.msg
	UbicodersPrimeRequest.msg
	UlogStream.msg
```

## Step 5.3: the MAVLink messages (dialect XML)

A MAVLink dialect is an XML file that lists messages. The build turns it into C headers for PX4, and `make_dialect.sh` (step 5.12) turns the same file into a Python module.

Create the folder `src/modules/mavlink/dialects` and in it the file `ubicoders_msgs.xml`:

```xml
<?xml version="1.0"?>
<mavlink>
  <!--
    Ubicoders lab dialect.

    PX4's development.xml (which pulls in common, standard and minimal) plus the two
    messages of the ubicoders prime lab. The file lives in the PX4 tree instead of the
    mavlink submodule so it survives submodule updates; src/modules/mavlink/CMakeLists.txt
    picks it up when a board sets CONFIG_MAVLINK_DIALECT="ubicoders_msgs".

    Message IDs must not collide with anything in the included dialects (they currently
    stop below 13000). 50100 and 50101 are unused.
  -->
  <include>../mavlink/message_definitions/v1.0/development.xml</include>
  <version>3</version>
  <dialect>0</dialect>
  <messages>
    <message id="50100" name="UBICODERS_PRIME_REQUEST">
      <description>Ubicoders lab: a companion asks the autopilot whether a number is prime.</description>
      <field type="int32_t" name="number">Number to test. Published on the ubicoders_prime_request uORB topic.</field>
    </message>
    <message id="50101" name="UBICODERS_PRIME_RESULT">
      <description>Ubicoders lab: the autopilot's answer, sent when the ubicoders_prime uORB topic updates.</description>
      <field type="int32_t" name="number">The number that was tested.</field>
      <field type="uint8_t" name="is_prime">1 if the number is prime, 0 if not.</field>
    </message>
  </messages>
</mavlink>
```

- The `include` line keeps every standard message: `development.xml` includes `common.xml` and the others.
- The `include` path is relative to this file. It points into the `mavlink` submodule.
- Message IDs above 255 only exist in MAVLink 2. That is fine: PX4 and the script both use MAVLink 2.
- The file stays in the PX4 tree, so a submodule update does not delete it.

## Step 5.4: let the build use this dialect

The build normally takes the dialect XML from the `mavlink` submodule only.
This change makes it use `src/modules/mavlink/dialects/<name>.xml` when that file exists.

Open `src/modules/mavlink/CMakeLists.txt` and find the block that starts with `# generate the primary dialect`. It looks like this now:

```cmake
# generate the primary dialect
add_custom_command(
	OUTPUT ${MAVLINK_LIBRARY_DIR}/${CONFIG_MAVLINK_DIALECT}/${CONFIG_MAVLINK_DIALECT}.h
	COMMAND
		${PYTHON_EXECUTABLE} ${MAVLINK_GIT_DIR}/pymavlink/tools/mavgen.py
			--lang C --wire-protocol 2.0
			--output ${MAVLINK_LIBRARY_DIR}
			${MAVLINK_GIT_DIR}/message_definitions/v1.0/${CONFIG_MAVLINK_DIALECT}.xml > ${CMAKE_CURRENT_BINARY_DIR}/mavgen_${CONFIG_MAVLINK_DIALECT}.log
	DEPENDS
		git_mavlink_v2
		${MAVLINK_GIT_DIR}/pymavlink/tools/mavgen.py
		${MAVLINK_GIT_DIR}/message_definitions/v1.0/${CONFIG_MAVLINK_DIALECT}.xml
		${BOARD_DEFCONFIG}

		# generate after uAvionix
		mavlink_c_generate_uavionix
		${MAVLINK_LIBRARY_DIR}/${MAVLINK_DIALECT_UAVIONIX}/${MAVLINK_DIALECT_UAVIONIX}.h

	COMMENT "Generating Mavlink ${CONFIG_MAVLINK_DIALECT}: ${MAVLINK_GIT_DIR_RELATIVE}/message_definitions/v1.0/${CONFIG_MAVLINK_DIALECT}.xml"
)
```

Replace the whole block with:

```cmake
# generate the primary dialect
# A dialect XML of the same name in src/modules/mavlink/dialects/ takes precedence over the
# mavlink submodule, so custom dialects can live in the PX4 tree (used by the ubicoders lab).
set(MAVLINK_DIALECT_XML ${MAVLINK_GIT_DIR}/message_definitions/v1.0/${CONFIG_MAVLINK_DIALECT}.xml)
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/dialects/${CONFIG_MAVLINK_DIALECT}.xml)
	set(MAVLINK_DIALECT_XML ${CMAKE_CURRENT_SOURCE_DIR}/dialects/${CONFIG_MAVLINK_DIALECT}.xml)
endif()
add_custom_command(
	OUTPUT ${MAVLINK_LIBRARY_DIR}/${CONFIG_MAVLINK_DIALECT}/${CONFIG_MAVLINK_DIALECT}.h
	COMMAND
		${PYTHON_EXECUTABLE} ${MAVLINK_GIT_DIR}/pymavlink/tools/mavgen.py
			--lang C --wire-protocol 2.0
			--output ${MAVLINK_LIBRARY_DIR}
			${MAVLINK_DIALECT_XML} > ${CMAKE_CURRENT_BINARY_DIR}/mavgen_${CONFIG_MAVLINK_DIALECT}.log
	DEPENDS
		git_mavlink_v2
		${MAVLINK_GIT_DIR}/pymavlink/tools/mavgen.py
		${MAVLINK_DIALECT_XML}
		${BOARD_DEFCONFIG}

		# generate after uAvionix
		mavlink_c_generate_uavionix
		${MAVLINK_LIBRARY_DIR}/${MAVLINK_DIALECT_UAVIONIX}/${MAVLINK_DIALECT_UAVIONIX}.h

	COMMENT "Generating Mavlink ${CONFIG_MAVLINK_DIALECT}: ${MAVLINK_DIALECT_XML}"
)
```

Three lines inside the block change from the long submodule path to `${MAVLINK_DIALECT_XML}`, and six lines are new at the top.

## Step 5.5: select the dialect in the board files

`CONFIG_MAVLINK_DIALECT` tells the build which dialect to compile into PX4. Without it the board uses `common`, which does not know the two new messages.

In `boards/px4/fmu-v6x/default.px4board` and `boards/px4/sitl/default.px4board`, change the existing line

```text
CONFIG_MODULES_MAVLINK=y
CONFIG_MAVLINK_DIALECT="development"
CONFIG_MODULES_MC_ATT_CONTROL=y
```

to:

```text
CONFIG_MODULES_MAVLINK=y
CONFIG_MAVLINK_DIALECT="ubicoders_msgs"
CONFIG_MODULES_MC_ATT_CONTROL=y
```

`boards/px4/fmu-v5/default.px4board` and `boards/px4/fmu-v6c/default.px4board` have no dialect line yet. Add it right after `CONFIG_MODULES_MAVLINK=y`:

```text
CONFIG_MODULES_MAVLINK=y
CONFIG_MAVLINK_DIALECT="ubicoders_msgs"
CONFIG_MODULES_MC_ATT_CONTROL=y
```

Do not remove any other line.

## Step 5.6: the receiver header

`MavlinkReceiver` is the part of PX4 that reads every incoming MAVLink message. It gets a new handler and a new publication.

Open `src/modules/mavlink/mavlink_receiver.h`.

a) Include the new topic, after `tune_control.h`:

```cpp
#include <uORB/topics/tune_control.h>
#include <uORB/topics/ubicoders_prime_request.h>
#include <uORB/topics/vehicle_attitude.h>
```

b) Declare the handler, right after `void handle_message(mavlink_message_t *msg);`:

```cpp
	void handle_message(mavlink_message_t *msg);

	// ubicoders lab (only used with the ubicoders_msgs dialect)
	void handle_message_ubicoders_prime_request(mavlink_message_t *msg);
	void handle_messages_in_gimbal_mode(mavlink_message_t &msg);
```

c) Add the publication at the end of the list of `uORB::Publication` members, after `_rates_sp_pub`:

```cpp
	uORB::Publication<vehicle_rates_setpoint_s>		_rates_sp_pub{ORB_ID(vehicle_rates_setpoint)};
	uORB::Publication<ubicoders_prime_request_s>		_ubicoders_prime_request_pub{ORB_ID(ubicoders_prime_request)}; // ubicoders lab
```

## Step 5.7: the receive handler

Open `src/modules/mavlink/mavlink_receiver.cpp`.

a) Add the handler function right before `MavlinkReceiver::handle_message(...)`. The neighbouring lines are the end of `acknowledge()` above and the start of `handle_message()` below:

```cpp
	_cmd_ack_pub.publish(command_ack);
}

#if defined(MAVLINK_MSG_ID_UBICODERS_PRIME_REQUEST)
void
MavlinkReceiver::handle_message_ubicoders_prime_request(mavlink_message_t *msg)
{
	// ubicoders lab: hand the number from the companion to the ubicoders_prime app through uORB
	mavlink_ubicoders_prime_request_t request;
	mavlink_msg_ubicoders_prime_request_decode(msg, &request);

	ubicoders_prime_request_s ubicoders_prime_request{};
	ubicoders_prime_request.timestamp = hrt_absolute_time();
	ubicoders_prime_request.number = request.number;

	_ubicoders_prime_request_pub.publish(ubicoders_prime_request);
}
#endif // MAVLINK_MSG_ID_UBICODERS_PRIME_REQUEST

void
MavlinkReceiver::handle_message(mavlink_message_t *msg)
```

b) In `handle_message()`, add a `case` as the first entry of the `switch`:

```cpp
	switch (msg->msgid) {
#if defined(MAVLINK_MSG_ID_UBICODERS_PRIME_REQUEST)

	case MAVLINK_MSG_ID_UBICODERS_PRIME_REQUEST:
		handle_message_ubicoders_prime_request(msg);
		break;
#endif // MAVLINK_MSG_ID_UBICODERS_PRIME_REQUEST

	case MAVLINK_MSG_ID_COMMAND_LONG:
```

- `mavlink_msg_ubicoders_prime_request_decode()` and `MAVLINK_MSG_ID_UBICODERS_PRIME_REQUEST` are made by the build from the XML of step 5.3.
- The `#if defined(...)` guards keep PX4 building for boards that use another dialect.

## Step 5.8: the stream that sends the answer

A stream is a class that sends one MAVLink message. PX4 calls its `send()` at the configured rate.

Create `src/modules/mavlink/streams/UBICODERS_PRIME_RESULT.hpp`:

```cpp
/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

// Ubicoders lab: only compiled when the board uses the "ubicoders_msgs" dialect
#if defined(MAVLINK_MSG_ID_UBICODERS_PRIME_RESULT)

#ifndef UBICODERS_PRIME_RESULT_HPP
#define UBICODERS_PRIME_RESULT_HPP

#include <uORB/topics/ubicoders_prime.h>

class MavlinkStreamUbicodersPrimeResult : public MavlinkStream
{
public:
	static MavlinkStream *new_instance(Mavlink *mavlink) { return new MavlinkStreamUbicodersPrimeResult(mavlink); }

	static constexpr const char *get_name_static() { return "UBICODERS_PRIME_RESULT"; }
	static constexpr uint16_t get_id_static() { return MAVLINK_MSG_ID_UBICODERS_PRIME_RESULT; }

	const char *get_name() const override { return get_name_static(); }
	uint16_t get_id() override { return get_id_static(); }

	unsigned get_size() override
	{
		return _ubicoders_prime_sub.advertised() ? MAVLINK_MSG_ID_UBICODERS_PRIME_RESULT_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES : 0;
	}

private:
	explicit MavlinkStreamUbicodersPrimeResult(Mavlink *mavlink) : MavlinkStream(mavlink) {}

	uORB::Subscription _ubicoders_prime_sub{ORB_ID(ubicoders_prime)};

	bool send() override
	{
		ubicoders_prime_s data;

		// send only when the app has published a new answer
		if (_ubicoders_prime_sub.update(&data)) {
			mavlink_ubicoders_prime_result_t msg{};
			msg.number = data.number;
			msg.is_prime = data.is_prime ? 1 : 0;

			mavlink_msg_ubicoders_prime_result_send_struct(_mavlink->get_channel(), &msg);
			return true;
		}

		return false;
	}
};

#endif // UBICODERS_PRIME_RESULT_HPP
#endif // MAVLINK_MSG_ID_UBICODERS_PRIME_RESULT
```

- `send()` sends a message only when `ubicoders_prime` has a new answer. So each answer goes out once.
- `get_size()` returns 0 until the topic exists. PX4 uses it to plan the link bandwidth.

## Step 5.9: register the stream

Open `src/modules/mavlink/mavlink_messages.cpp`.

a) Include the stream header after `streams/TIMESYNC.hpp`:

```cpp
#include "streams/TIMESYNC.hpp"
#include "streams/UBICODERS_PRIME_RESULT.hpp"
#include "streams/VFR_HUD.hpp"
```

b) Add it to `streams_list`, after the `TIMESYNC` entry:

```cpp
#if defined(TIMESYNC_HPP)
	create_stream_list_item<MavlinkStreamTimesync>(),
#endif // TIMESYNC_HPP
#if defined(UBICODERS_PRIME_RESULT_HPP)
	create_stream_list_item<MavlinkStreamUbicodersPrimeResult>(),
#endif // UBICODERS_PRIME_RESULT_HPP
```

## Step 5.10: turn the stream on

A registered stream is off until it gets a rate. `Mavlink::configure_streams_to_default()` sets the rates for each link mode.

Open `src/modules/mavlink/mavlink_main.cpp` and add the stream at the top of three modes.

`MAVLINK_MODE_NORMAL` (telemetry radio):

```cpp
	case MAVLINK_MODE_NORMAL:
#if defined(MAVLINK_MSG_ID_UBICODERS_PRIME_RESULT)
		configure_stream_local("UBICODERS_PRIME_RESULT", 10.0f); // ubicoders lab
#endif // MAVLINK_MSG_ID_UBICODERS_PRIME_RESULT
		configure_stream_local("ADSB_VEHICLE", unlimited_rate);
```

`MAVLINK_MODE_ONBOARD` (companion computer):

```cpp
	case MAVLINK_MODE_ONBOARD:
#if defined(MAVLINK_MSG_ID_UBICODERS_PRIME_RESULT)
		configure_stream_local("UBICODERS_PRIME_RESULT", 10.0f); // ubicoders lab
#endif // MAVLINK_MSG_ID_UBICODERS_PRIME_RESULT
		// Note: streams requiring low latency come first
```

`MAVLINK_MODE_CONFIG` (USB):

```cpp
	case MAVLINK_MODE_CONFIG: // USB
#if defined(MAVLINK_MSG_ID_UBICODERS_PRIME_RESULT)
		configure_stream_local("UBICODERS_PRIME_RESULT", 10.0f); // ubicoders lab
#endif // MAVLINK_MSG_ID_UBICODERS_PRIME_RESULT
		// Note: streams requiring low latency come first
```

10 Hz means the stream looks for a new answer up to 10 times per second.

## Step 5.11: the app answers requests

The app now waits for `ubicoders_prime_request` instead of counting.

Replace the whole file `src/modules/ubicoders/prime_app.hpp` with:

```cpp
#pragma once

#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <drivers/drv_hrt.h>
#include <lib/perf/perf_counter.h>

#include <uORB/Publication.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/ubicoders_prime.h>
#include <uORB/topics/ubicoders_prime_request.h>

using namespace time_literals;

class UbicodersPrime : public ModuleBase<UbicodersPrime>, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	UbicodersPrime();
	~UbicodersPrime() override;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	bool init();

	int print_status() override;

	/** @see ModuleBase. Run() only runs when a request arrives, so wake it once to see the stop request. */
	void request_stop() override
	{
		ModuleBase::request_stop();
		ScheduleNow();
	}

private:
	void Run() override;

	static bool is_prime(int32_t n);

	// Publications
	uORB::Publication<ubicoders_prime_s> _ubicoders_prime_pub{ORB_ID(ubicoders_prime)};

	// Subscriptions: runs Run() every time a new request is published
	uORB::SubscriptionCallbackWorkItem _ubicoders_prime_request_sub{this, ORB_ID(ubicoders_prime_request)};

	// Performance (perf) counters
	perf_counter_t _loop_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};
	perf_counter_t _loop_interval_perf{perf_alloc(PC_INTERVAL, MODULE_NAME": interval")};
};
```

Replace the whole file `src/modules/ubicoders/prime_app.cpp` with:

```cpp
#include "prime_app.hpp"

UbicodersPrime::UbicodersPrime() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::lp_default)
{
}

UbicodersPrime::~UbicodersPrime()
{
	perf_free(_loop_perf);
	perf_free(_loop_interval_perf);
}

bool UbicodersPrime::init()
{
	// run Run() every time a new ubicoders_prime_request is published
	if (!_ubicoders_prime_request_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

bool UbicodersPrime::is_prime(int32_t n)
{
	if (n < 2) {
		return false;
	}

	// trial division: try every divisor d with d * d <= n
	for (int32_t d = 2; d <= n / d; d++) {
		if (n % d == 0) {
			return false;
		}
	}

	return true;
}

void UbicodersPrime::Run()
{
	if (should_exit()) {
		_ubicoders_prime_request_sub.unregisterCallback();
		exit_and_cleanup();
		return;
	}

	perf_begin(_loop_perf);
	perf_count(_loop_interval_perf);

	// a new request arrived: answer with the same number and whether it is prime
	if (_ubicoders_prime_request_sub.updated()) {
		ubicoders_prime_request_s request;
		_ubicoders_prime_request_sub.copy(&request);

		ubicoders_prime_s data{};
		data.timestamp = hrt_absolute_time();
		data.number = request.number;
		data.is_prime = is_prime(request.number);
		_ubicoders_prime_pub.publish(data);
	}

	perf_end(_loop_perf);
}

int UbicodersPrime::task_spawn(int argc, char *argv[])
{
	UbicodersPrime *instance = new UbicodersPrime();

	if (instance) {
		_object.store(instance);
		_task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;

	return PX4_ERROR;
}

int UbicodersPrime::print_status()
{
	perf_print_counter(_loop_perf);
	perf_print_counter(_loop_interval_perf);
	return 0;
}

int UbicodersPrime::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int UbicodersPrime::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Ubicoders lab app. Waits for a number on the ubicoders_prime_request topic and
publishes the same number and whether it is prime on the ubicoders_prime topic.
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("ubicoders_prime", "template");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int ubicoders_prime_main(int argc, char *argv[])
{
	return UbicodersPrime::main(argc, argv);
}
```

What changed since LAB 4:

- New includes: `SubscriptionCallback.hpp` and the topic `ubicoders_prime_request.h`.
- `_number` (the counter) is gone. `_ubicoders_prime_request_sub` is new: a `SubscriptionCallbackWorkItem` that schedules `Run()` every time a request is published.
- `init()` calls `registerCallback()` instead of `ScheduleOnInterval(1_s)`.
- `Run()` copies the request and publishes `ubicoders_prime` with the same number and the answer.
- `request_stop()` is new. `Run()` now only runs when a request arrives, so `ubicoders_prime stop` wakes it once to let it exit.

## Step 5.12: make the Python dialect

Python needs the same message definitions as PX4. `mavgen` from pymavlink makes them from the XML of step 5.3.

Create `ubicoders_python_example/make_dialect.sh`:

```bash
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
```

## Step 5.13: Python packages

Create `ubicoders_python_example/requirements.txt`:

```text
pymavlink
pyserial
```

`pymavlink` reads and writes MAVLink. `pyserial` opens the USB or radio serial port.

## Step 5.14: the Python script

Create `ubicoders_python_example/ask_prime.py`:

```python
#!/usr/bin/env python3
"""Ask PX4 whether a number is prime, over MAVLink.

Usage:
    python3 ask_prime.py <port or udp url> <number>

Examples:
    python3 ask_prime.py /dev/ttyACM0 97             # flight controller on USB
    python3 ask_prime.py udpin:0.0.0.0:14550 97      # PX4 that sends MAVLink to UDP port 14550

Run ./make_dialect.sh once first: it writes ubicoders_msgs.py, which this script imports.
"""

import os
import sys
import time

# The ubicoders messages have IDs above 255, so they only exist in MAVLink 2.
os.environ["MAVLINK20"] = "1"

from pymavlink import mavutil  # noqa: E402

try:
    import ubicoders_msgs  # noqa: E402
except ImportError:
    sys.exit("ubicoders_msgs.py not found: run ./make_dialect.sh first")

# Make pymavlink use our dialect (common messages plus the two ubicoders messages).
mavutil.mavlink = ubicoders_msgs
mavutil.current_dialect = "ubicoders_msgs"

TIMEOUT_S = 5.0


def main():
    if len(sys.argv) != 3:
        print(__doc__)
        return 1

    device = sys.argv[1]
    number = int(sys.argv[2])

    # open the serial port or UDP socket
    conn = mavutil.mavlink_connection(device, baud=57600)

    # wait until PX4 is heard, so we know the link works (and, for UDP, where to send)
    print("waiting for a heartbeat from PX4 ...")
    if conn.wait_heartbeat(timeout=TIMEOUT_S) is None:
        print("no heartbeat from PX4")
        return 1
    print(f"heartbeat from system {conn.target_system}")

    # send the question
    conn.mav.ubicoders_prime_request_send(number)
    print(f"sent UBICODERS_PRIME_REQUEST number={number}")

    # wait for the answer for the same number
    deadline = time.time() + TIMEOUT_S
    while time.time() < deadline:
        msg = conn.recv_match(type="UBICODERS_PRIME_RESULT", blocking=True, timeout=1.0)
        if msg is None or msg.number != number:
            continue
        if msg.is_prime:
            print(f"{number} is prime")
        else:
            print(f"{number} is not prime")
        return 0

    print("no UBICODERS_PRIME_RESULT from PX4")
    return 1


if __name__ == "__main__":
    sys.exit(main())
```

- `mavutil.mavlink = ubicoders_msgs` makes pymavlink use our dialect instead of its default one.
- `wait_heartbeat()` checks that PX4 is there before asking.
- `ubicoders_prime_request_send()` and the type name `UBICODERS_PRIME_RESULT` come from the generated `ubicoders_msgs.py`.

## Step 5.15: build, flash and check

Build and flash the firmware (use your own target: `px4_fmu-v5_default`, `px4_fmu-v6c_default` or `px4_fmu-v6x_default`):

```bash
# compile the firmware and flash it to the board on USB
docker compose run --rm px4 make px4_fmu-v6c_default upload
```

Prepare Python. The commands are for Linux or WSL:

```bash
# go to the Python folder
cd ubicoders_python_example
# install pymavlink and pyserial
pip3 install -r requirements.txt
# make ubicoders_msgs.py from the dialect XML
bash make_dialect.sh
```

Only one program can open a serial port at a time. Close QGroundControl before the script uses the USB port.

```bash
# ask PX4 about 97 over USB (find your port with: ls /dev/ttyACM*)
python3 ask_prime.py /dev/ttyACM0 97
# ask about a number that is not prime
python3 ask_prime.py /dev/ttyACM0 91
```

The script prints `97 is prime` and `91 is not prime`.

Watch the uORB side in the PX4 shell (QGroundControl, Analyze Tools, MAVLink Console):

```sh
# the last request that came in over MAVLink
listener ubicoders_prime_request
# the last answer of the app
listener ubicoders_prime
# the app is now woken by requests; the interval counter shows the time between requests
ubicoders_prime status
```

If you have a second link (for example QGroundControl on a telemetry radio and the script on USB), keep the shell open and run the two `listener` commands after each question.
With USB only, run the script first, then open QGroundControl: `listener` prints the last message of each topic.

## If something goes wrong

- It builds, but `listener ubicoders_prime_request` says the topic was never published: check `CONFIG_MAVLINK_DIALECT="ubicoders_msgs"` in your board file (step 5.5) and step 5.4. With another dialect the `#if defined(...)` guards leave the new code out without any error.
- `ubicoders_msgs.py not found`: run `bash make_dialect.sh` in `ubicoders_python_example`.
- `make_dialect.sh` cannot find `development.xml`: the `mavlink` submodule is missing. Build the firmware once; the build checks it out.
- `no heartbeat from PX4`: wrong port, or QGroundControl still holds the port.
- `no UBICODERS_PRIME_RESULT from PX4`: the board still runs the old firmware, or the request never arrived (check `listener ubicoders_prime_request`).
