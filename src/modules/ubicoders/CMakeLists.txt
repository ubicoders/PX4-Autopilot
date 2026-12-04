px4_add_module(
	MODULE modules__ubicoders # [modules]__[folder name]
	MAIN ubicoders_prime # shell command name, entry point is ubicoders_prime_main()
	SRCS
		prime_app.hpp
		prime_app.cpp
	DEPENDS
		px4_work_queue
	)
