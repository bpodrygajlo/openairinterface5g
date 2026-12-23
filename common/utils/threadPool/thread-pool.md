<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# Thread pool

The **thread pool** is a working server, made of a set of worker threads that can be mapped on CPU cores.

All the thread pool functions are thread safe. The functions executed by worker threads are provided by the thread pool client, so the client has to handle the concurrency/parallel execution of his functions.

A free worker takes the oldest task of the highest priority, so no task waits while a worker sleeps. A task inherits the
priority of the task that pushes it.

## Rules for the tasks

A task in the pool does not wait for other tasks nor for a device: a waiting task holds a worker, and with enough of them
the pool stops. `join_task_ans()` is for threads outside of the pool.

- `task_step.h`: a serial part that depends on parallel tasks is run by the last one of them. The data of the steps belongs
  to the job, not to the stack of the task that pushed them.
  `parallel_step_start()` runs the items of a step in a given number of tasks.
- `job_runner.h`: independent jobs in parallel, up to the number of buffer sets. The others wait in submission order, up to
  a limit. The caller decides what happens to a job refused at this limit.
- `ordered_chain.h`: serial work in sequence order (e.g. indications to the MAC) after work that completes in any order.
- A device is waited for by a thread of its own, that pushes a task when the device has finished.

See header file doxygen comments for detailed description of the API
