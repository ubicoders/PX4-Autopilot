# LAB 4: the prime counter app

In this lab you write a new PX4 app from scratch.

The app counts 1, 2, 3 and so on up to 1000, then starts again at 1.
It makes one number per second.
For each number it publishes a uORB message with the number and whether the number is prime.
You will see these messages in the PX4 shell with `listener ubicoders_prime`.

- Start branch: `ubicoders_v1.17.0_lab4_start` (PX4 v1.17.0 plus the Docker build files, and this file).
- Finished lab: `ubicoders_v1.17.0_lab4_solution`. Compare with it if you get stuck.

## What you will change

| Step | File | What you do |
|---|---|---|
| 4.1 | `msg/UbicodersPrime.msg` | new file: the uORB message |
| 4.2 | `msg/CMakeLists.txt` | add one line |
| 4.3 | `src/modules/ubicoders/Kconfig` | new file: the build option |
| 4.4 | `src/modules/ubicoders/CMakeLists.txt` | new file: how to build the app |
| 4.5 | `src/modules/ubicoders/prime_app.hpp` | new file: the app class |
| 4.6 | `src/modules/ubicoders/prime_app.cpp` | new file: the app code |
| 4.7 | `boards/px4/<board>/default.px4board` | add one line in four board files |
| 4.8 | `ROMFS/px4fmu_common/init.d/rcS` | start the app at boot (flight controller) |
| 4.9 | `ROMFS/px4fmu_common/init.d-posix/rcS` | start the app at boot (simulator) |
| 4.10 | | build, flash and check |

All paths are relative to your `PX4-Autopilot` folder.
Files must keep Unix line endings (LF). Most editors keep them; VS Code shows `LF` in the status bar.

## Step 0: get the start branch

```bash
# go to your PX4 folder
cd PX4-Autopilot
# download the lab branches from GitHub
git fetch origin
# switch to the start branch of this lab
git checkout ubicoders_v1.17.0_lab4_start
```

## Step 4.1: the uORB message

uORB is the message bus inside PX4. Apps talk to each other by publishing and subscribing to topics.
A topic is described by a `.msg` file. The build turns it into a C++ struct.

Create the file `msg/UbicodersPrime.msg`:

```text
uint64 timestamp  # time since system start (microseconds)
int32 number
bool is_prime
```

- Each line is one field: a type and a name.
- Every uORB message needs the field `uint64 timestamp`. Without it the build stops with an error.
- From this file the build makes the header `uORB/topics/ubicoders_prime.h` with the struct `ubicoders_prime_s`.
- The topic name is the file name in snake case: `ubicoders_prime`.

## Step 4.2: register the message

Only the `.msg` files listed in `msg/CMakeLists.txt` are built.

Open `msg/CMakeLists.txt` and find the list that starts with `set(msg_files`.
Add the line `UbicodersPrime.msg` right after `UavcanParameterValue.msg` (the list is in alphabetical order).
Start the line with a tab, like the lines around it:

```cmake
	UavcanParameterValue.msg
	UbicodersPrime.msg
	UlogStream.msg
```

## Step 4.3: the build option (Kconfig)

Create the folder `src/modules/ubicoders` and in it the file `Kconfig`:

```kconfig
menuconfig MODULES_UBICODERS
	bool "ubicoders"
	default n
	---help---
		Enable the ubicoders lab app (shell command ubicoders_prime)
```

- This declares a build option named `CONFIG_MODULES_UBICODERS`.
- `default n` means the app is not built unless a board file turns it on (step 4.7).
- PX4 finds this file by itself: `src/modules/Kconfig` includes every `*/Kconfig` below it.
- Indent with tabs, as shown.

## Step 4.4: how to build the app (CMakeLists.txt)

Create `src/modules/ubicoders/CMakeLists.txt`:

```cmake
px4_add_module(
	MODULE modules__ubicoders # [modules]__[folder name]
	MAIN ubicoders_prime # shell command name, entry point is ubicoders_prime_main()
	SRCS
		prime_app.hpp
		prime_app.cpp
	DEPENDS
		px4_work_queue
	)
```

- `MODULE` is the name of the library the build makes. It must be unique in PX4.
- `MAIN` is the shell command. The entry function in the code must be named `<MAIN>_main`, so here `ubicoders_prime_main`.
- `SRCS` lists the source files.
- `DEPENDS px4_work_queue` is needed because the app runs on a work queue.
- The board option `CONFIG_MODULES_UBICODERS=y` makes the build look in the folder `src/modules/ubicoders`. The folder name must match the option name.

## Step 4.5: the app class (prime_app.hpp)

Create `src/modules/ubicoders/prime_app.hpp`:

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
#include <uORB/topics/ubicoders_prime.h>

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

private:
	void Run() override;

	static bool is_prime(int32_t n);

	// Publications
	uORB::Publication<ubicoders_prime_s> _ubicoders_prime_pub{ORB_ID(ubicoders_prime)};

	// the number published last (counts 1 to 1000, then starts again at 1)
	int32_t _number{0};

	// Performance (perf) counters
	perf_counter_t _loop_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};
	perf_counter_t _loop_interval_perf{perf_alloc(PC_INTERVAL, MODULE_NAME": interval")};
};
```

- `ModuleBase` gives the app the shell commands `start`, `stop` and `status`.
- `ModuleParams` lets the app use PX4 parameters. This app does not use any yet.
- `px4::ScheduledWorkItem` runs the app on a work queue: a thread that PX4 shares between several apps. This saves memory compared to a task of its own.
- `_ubicoders_prime_pub` is the one publication of the app: it publishes on the topic `ubicoders_prime`.
- The perf counters measure how long `Run()` takes and how often it runs. `status` prints them.

## Step 4.6: the app code (prime_app.cpp)

Create `src/modules/ubicoders/prime_app.cpp`:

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
	// run Run() once per second
	ScheduleOnInterval(1_s);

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
		ScheduleClear();
		exit_and_cleanup();
		return;
	}

	perf_begin(_loop_perf);
	perf_count(_loop_interval_perf);

	// next number: 1, 2, ... 1000, then start again at 1
	_number++;

	if (_number > 1000) {
		_number = 1;
	}

	ubicoders_prime_s data{};
	data.timestamp = hrt_absolute_time();
	data.number = _number;
	data.is_prime = is_prime(_number);
	_ubicoders_prime_pub.publish(data);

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
Ubicoders lab app. Counts 1 to 1000, one number per second, and publishes
each number and whether it is prime on the ubicoders_prime topic.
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

- The constructor puts the app on the work queue `lp_default` (low priority). Counting once per second is not time critical.
- `init()` calls `ScheduleOnInterval(1_s)`: the work queue now calls `Run()` once per second.
- `Run()` makes the next number, fills a `ubicoders_prime_s` message and publishes it.
- `is_prime()` uses trial division: a number is prime if no divisor from 2 up to its square root divides it.
- `task_spawn()` is called by `ubicoders_prime start`. It creates the app and calls `init()`.
- `ubicoders_prime_main()` is the entry point that the shell calls for `ubicoders_prime <command>`.

## Step 4.7: turn the app on in the board files

A module is only built for a board if the board file turns it on.
Add the line `CONFIG_MODULES_UBICODERS=y` right after `CONFIG_MODULES_TEMPERATURE_COMPENSATION=y` in each of these four files (the lines are in alphabetical order). Do not remove any other line.

`boards/px4/fmu-v5/default.px4board`:

```text
CONFIG_MODULES_TEMPERATURE_COMPENSATION=y
CONFIG_MODULES_UBICODERS=y
CONFIG_MODULES_UUV_ATT_CONTROL=y
```

`boards/px4/fmu-v6c/default.px4board`:

```text
CONFIG_MODULES_TEMPERATURE_COMPENSATION=y
CONFIG_MODULES_UBICODERS=y
CONFIG_MODULES_UXRCE_DDS_CLIENT=y
```

`boards/px4/fmu-v6x/default.px4board`:

```text
CONFIG_MODULES_TEMPERATURE_COMPENSATION=y
CONFIG_MODULES_UBICODERS=y
CONFIG_MODULES_UXRCE_DDS_CLIENT=y
```

`boards/px4/sitl/default.px4board` (the simulator):

```text
CONFIG_MODULES_TEMPERATURE_COMPENSATION=y
CONFIG_MODULES_UBICODERS=y
CONFIG_MODULES_UUV_ATT_CONTROL=y
```

Your own flight controller only needs its own file. Doing all four keeps every board the same.

## Step 4.8: start the app at boot (flight controller)

`rcS` is the startup script of PX4. Every command in it runs once at boot.

Open `ROMFS/px4fmu_common/init.d/rcS`. Go to the end of the file.
After the line `mavlink boot_complete`, add an empty line, a comment and the start command:

```sh
#
# Boot is complete, inform MAVLink app(s) that the system is now fully up and running.
#
mavlink boot_complete

# ubicoders lab app
ubicoders_prime start
```

## Step 4.9: start the app at boot (simulator)

The simulator (SITL) uses its own startup script.

Open `ROMFS/px4fmu_common/init.d-posix/rcS`. Near the end, add the same lines after `mavlink boot_complete` and before `replay trystart`:

```sh
mavlink boot_complete

# ubicoders lab app
ubicoders_prime start
replay trystart
```

## Step 4.10: build, flash and check

Run these from the `PX4-Autopilot` folder. Use the target of your own board: `px4_fmu-v5_default`, `px4_fmu-v6c_default` or `px4_fmu-v6x_default`.

```bash
# build the Docker image (only once; skip it if you did it in an earlier lab)
docker compose build
# compile the firmware and flash it to the board on USB
docker compose run --rm px4 make px4_fmu-v6c_default upload
```

Open the PX4 shell: in QGroundControl go to Analyze Tools, then MAVLink Console. Type:

```sh
# is the app running? prints its perf counters (cycle time and interval, about 1 s)
ubicoders_prime status
# lists the work queues; ubicoders_prime is an item on wq:lp_default
work_queue status
# prints the newest ubicoders_prime message: timestamp, number and is_prime
listener ubicoders_prime
# prints 5 messages in a row, one per second
listener ubicoders_prime -n 5
# live rate of the topic, about 1 Hz (press q or Ctrl+C to quit)
uorb top ubicoders_prime
```

Plain `uorb top` only lists topics that some app subscribes to. Nothing subscribes to `ubicoders_prime` yet, so give the topic name.

Check: `is_prime` is `True` for 2, 3, 5, 7, 11, 13 and `False` for 1, 4, 6, 8, 9.

You can also stop and start the app by hand:

```sh
# stop the app (the topic stops updating)
ubicoders_prime stop
# start it again (it counts from 1 again)
ubicoders_prime start
```

## If something goes wrong

- `uORB/topics/ubicoders_prime.h: No such file or directory`: the message is missing from `msg/CMakeLists.txt` (step 4.2).
- `nsh: ubicoders_prime: command not found`: the board file line is missing (step 4.7), or you flashed an old build.
- The app runs only after you start it by hand: check the `rcS` lines (step 4.8).
- `Kconfig` or board file errors after editing on Windows: the file has CRLF line endings. Save it with LF.
