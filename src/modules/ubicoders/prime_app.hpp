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
