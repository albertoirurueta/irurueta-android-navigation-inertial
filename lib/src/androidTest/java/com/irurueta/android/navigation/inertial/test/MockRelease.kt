/*
 * Copyright (C) 2026 Alberto Irurueta Carro (alberto@irurueta.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *         http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

package com.irurueta.android.navigation.inertial.test

import io.mockk.clearAllStubsFromMemory
import io.mockk.unmockkAll

/**
 * Releases every MockK mock and spy created so far. Call it once per test class, from an
 * `@AfterClass` method (`@JvmStatic` in the companion object), in every test class that creates
 * a mock or a spy, directly or through a helper.
 *
 * MockK keeps each mock and spy, with its recorded calls and answers, until it is garbage
 * collected, and it instruments the classes it mocks (and the classes returned by the calls it
 * records) for as long as one of those mocks is alive. In a test run all classes share one virtual
 * machine, so a mock that is not released keeps using memory and keeps other classes
 * instrumented in tests that have nothing to do with it: a call to an instrumented class goes
 * through the mocking agent and allocates, which broke a test that checks that some code does not
 * allocate.
 *
 * - `unmockkAll` cancels the static, object and constructor mocks (it is what `MockKRule` does
 *   when a test finishes, and it does not release regular mocks and spies).
 * - `clearAllStubsFromMemory` removes every regular mock and spy from the registry of MockK,
 *   which disposes it and removes its instrumentation. The mocks cannot be used afterwards, so
 *   it must only be called when the tests of the class are over.
 *
 * It is called once per class and not after every test because removing the instrumentation of
 * a class and putting it back for the next test makes the virtual machine retransform the class
 * each time: with a release after every test, the full unit suite spent most of its time in
 * that (about 87% of the processor time of a run that had not finished after 43 minutes).
 */
fun releaseMocks() {
    unmockkAll()
    clearAllStubsFromMemory()
}
