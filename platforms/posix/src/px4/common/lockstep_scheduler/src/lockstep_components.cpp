/****************************************************************************
 *
 *   Copyright (c) 2020 PX4 Development Team. All rights reserved.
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

#ifndef MODULE_NAME
#define MODULE_NAME "lockstep"
#endif

#include <lockstep_scheduler/lockstep_components.h>

#include <drivers/drv_hrt.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/tasks.h>
#include <chrono>
#include <limits.h>

LockstepComponents::LockstepComponents(bool no_cleanup_on_destroy)
	: _no_cleanup_on_destroy(no_cleanup_on_destroy)
{
	px4_sem_init(&_components_sem, 0, 0);
}

LockstepComponents::~LockstepComponents()
{
	// Trying to destroy a condition variable with threads currently blocked on it results in undefined behavior.
	// Therefore we allow the caller not to cleanup and let the OS take care of that.
	if (!_no_cleanup_on_destroy) {
		px4_sem_destroy(&_components_sem);
	}
}

int LockstepComponents::register_component()
{
	for (int component = 0; component < (int)sizeof(int) * CHAR_BIT - 1; ++component) {
		while (true) {
			int expected = _components_used_bitset;

			if ((expected & (1 << component))) { // already used
				break;
			}

			if (_components_used_bitset.compare_exchange_weak(expected, expected | (1 << component))) {
				PX4_DEBUG("%s: got lockstep component %i", px4_get_taskname(), component);
				return 1 << component;
			}
		}
	}

	PX4_ERR("No more components left");
	return 0;
}

void LockstepComponents::unregister_component(int component)
{
	if (component <= 0) {
		return;
	}

	_components_progress_bitset.fetch_and(~component);
	_components_used_bitset.fetch_and(~component);

	int components_used_bitset = _components_used_bitset;

	if (_components_progress_bitset == components_used_bitset) {
		_components_progress_bitset = 0;
		release_waiter();
	}
}

void LockstepComponents::lockstep_progress(int component)
{
	if (component <= 0) {
		return;
	}

	// Use a bitset to mark progress of each component. We could also use a simple counter,
	// but this is more robust (e.g. if a component calls this multiple times per cycle).
	int prev_value = _components_progress_bitset.fetch_or(component);

	// proceed if this is the last component setting its bit
	if ((prev_value | component) == _components_used_bitset) {
		// Note: there's a minimal race condtion here during startup: if a thread is here, and another calls
		// register_component and is fast enough it can land here as well, thus leading to 2 unlocks in a cycle.
		// That is acceptable though.
		_components_progress_bitset = 0;
		release_waiter();
	}
}

void LockstepComponents::release_waiter()
{
	// This also runs while nothing is waiting, e.g. before wait_for_components() is first called, or every time
	// a work queue goes idle while no other component is registered. Each banked post would let the waiter
	// through one barrier without waiting.
	int value;

	if (px4_sem_getvalue(&_components_sem, &value) == 0 && value < 1) {
		px4_sem_post(&_components_sem);
	}
}

void LockstepComponents::wait_for_components()
{
	if (_components_used_bitset == 0) {
		return;
	}

	while (px4_sem_wait(&_components_sem) != 0) {}
}

void LockstepComponents::workqueue_busy()
{
	std::lock_guard<std::mutex> lock(_wq_mutex);
	++_active_workqueues;
}

void LockstepComponents::workqueue_idle()
{
	std::lock_guard<std::mutex> lock(_wq_mutex);

	if (_active_workqueues > 0) {
		--_active_workqueues;
	}

	if (_active_workqueues == 0) {
		_wq_cv.notify_all();
	}
}

void LockstepComponents::wait_for_workqueues_idle()
{
	std::unique_lock<std::mutex> lock(_wq_mutex);
	_wq_cv.wait(lock, [this]() { return _active_workqueues == 0; });
}

bool LockstepComponents::logger_wait(uint32_t timeout_ms)
{
	std::unique_lock<std::mutex> lock(_logger_mutex);

	if (_logger_shutdown) {
		return false;
	}

	_logger_registered = true;
	_logger_waiting = true;
	_logger_cv.notify_all();

	const bool triggered = _logger_cv.wait_for(
				       lock,
				       std::chrono::milliseconds(timeout_ms),
	[this]() { return _logger_trigger || _logger_shutdown || !_logger_registered; });

	if (triggered && _logger_trigger) {
		_logger_trigger = false;
		_logger_waiting = false;
		return true;
	}

	_logger_waiting = false;
	return false;
}

void LockstepComponents::logger_step()
{
	std::unique_lock<std::mutex> lock(_logger_mutex);

	if (!_logger_registered || _logger_shutdown) {
		return;
	}

	_logger_cv.wait(lock, [this]() { return _logger_waiting || !_logger_registered || _logger_shutdown; });

	if (!_logger_registered || _logger_shutdown) {
		return;
	}

	_logger_trigger = true;
	_logger_waiting = false;
	_logger_cv.notify_all();

	_logger_cv.wait(lock, [this]() { return _logger_waiting || !_logger_registered || _logger_shutdown; });
}

void LockstepComponents::logger_unregister()
{
	std::lock_guard<std::mutex> lock(_logger_mutex);
	_logger_shutdown = true;
	_logger_registered = false;
	_logger_waiting = false;
	_logger_trigger = false;
	_logger_cv.notify_all();
}

void LockstepComponents::wait_for_logger_ready(uint32_t timeout_ms)
{
	std::unique_lock<std::mutex> lock(_logger_mutex);
	_logger_cv.wait_for(
		lock,
		std::chrono::milliseconds(timeout_ms),
	[this]() { return (_logger_registered && _logger_waiting) || _logger_shutdown; });
}
