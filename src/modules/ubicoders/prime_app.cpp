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
