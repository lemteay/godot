/**************************************************************************/
/*  xpbd_step.h                                                           */
/**************************************************************************/

#pragma once

#include "core/math/math_funcs.h"
#include "core/object/callable_mp.h"
#include "core/object/message_queue.h"
#include "core/object/worker_thread_pool.h"

// The owner samples the rig, submits independent work, then publishes its
// results on the same frame. No mesh, collider or constraint assumptions.
class XPBDStep {
	WorkerThreadPool::TaskID task = WorkerThreadPool::INVALID_TASK_ID;
	bool pending = false;
	double elapsed = 0.0;
	double phase = 0.0;
	int rate = 0;

public:
	void reset_clock() {
		elapsed = 0.0;
		phase = 0.0;
		rate = 0;
	}

	// Keep actual elapsed time separate from the scheduling phase. In particular
	// a 144 Hz display needs a mix of two- and three-frame steps at 60 Hz.
	double advance(double p_delta, int p_rate, ObjectID p_id) {
		elapsed += p_delta;
		const bool promote = p_rate > rate && rate != 0;
		if (rate != p_rate) {
			rate = p_rate;
			// Stagger actors that enter the same detail level together.
			phase = double(p_id.hash()) / 4294967296.0;
		}
		if (rate > 0) {
			phase += p_delta * rate;
			if (phase < 1.0) {
				// Don't intentionally accumulate more than the solver's 1/30 s cap.
				if (!promote && elapsed + p_delta <= 1.0 / 30.0 + 1e-8) {
					return 0.0;
				}
				phase = 0.0;
			} else {
				phase -= Math::floor(phase);
			}
		}
		const double delta = elapsed;
		elapsed = 0.0;
		return delta;
	}

	template <auto Solve, auto Publish, typename T>
	void submit(T *p_owner, const String &p_name) {
		DEV_ASSERT(!pending);
		pending = true;
		WorkerThreadPool *pool = WorkerThreadPool::get_singleton();
		if (!Thread::is_main_thread() || !pool || pool->get_thread_count() < 2) {
			(p_owner->*Solve)();
			(p_owner->*Publish)();
			return;
		}
		task = pool->add_native_task([](void *p_data) {
			(static_cast<T *>(p_data)->*Solve)();
		}, p_owner, true, p_name);
		if (MessageQueue::get_singleton()->push_callable(callable_mp(p_owner, Publish)) != OK) {
			(p_owner->*Publish)();
		}
	}

	// A synchronous read may have consumed the result before the queued call.
	bool join() {
		if (!pending) {
			return false;
		}
		if (task != WorkerThreadPool::INVALID_TASK_ID) {
			ERR_FAIL_COND_V(WorkerThreadPool::get_singleton()->wait_for_task_completion(task) != OK, false);
			task = WorkerThreadPool::INVALID_TASK_ID;
		}
		pending = false;
		return true;
	}
};
