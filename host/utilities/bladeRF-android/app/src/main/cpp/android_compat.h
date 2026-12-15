/* Force-included into libbladeRF for Android: bionic has no pthread_cancel().
 * libbladeRF only cancels a sync worker that did not stop within 3 s; the
 * join that follows then waits for it instead. */
#pragma once
#include <pthread.h>
#define pthread_cancel(t) ((void)(t), 0)
