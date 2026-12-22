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
package com.irurueta.geometry.mesh;

/**
 * Listener to be notified of events of a {@link MeshSimplifier}, such as when simplification starts, ends or when
 * progress changes.
 * <p>
 * Methods are called from the thread running {@link MeshSimplifier#simplify(TriangleMesh3D)}. The simplifier is
 * locked while they are called, so its settings cannot be changed, but {@link MeshSimplifier#cancel()} can be called
 * to stop the run.
 */
public interface MeshSimplifierListener {

    /**
     * Called when simplification starts.
     *
     * @param simplifier simplifier raising the event.
     */
    void onSimplifyStart(MeshSimplifier simplifier);

    /**
     * Called when simplification ends successfully. It is not called when the run is cancelled or fails. It is too late
     * to cancel the run from this method.
     *
     * @param simplifier simplifier raising the event.
     */
    void onSimplifyEnd(MeshSimplifier simplifier);

    /**
     * Called when simplification progress changes significantly.
     *
     * @param simplifier simplifier raising the event.
     * @param progress   progress of the simplification expressed as a value between 0.0 and 1.0. It never decreases
     *                   within a run, and a successful run ends with 1.0.
     */
    void onSimplifyProgressChange(MeshSimplifier simplifier, float progress);
}
