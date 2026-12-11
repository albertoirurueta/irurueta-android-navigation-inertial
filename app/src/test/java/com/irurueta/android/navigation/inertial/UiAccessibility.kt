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

package com.irurueta.android.navigation.inertial

import androidx.compose.ui.semantics.SemanticsActions
import androidx.compose.ui.semantics.SemanticsNode
import androidx.compose.ui.semantics.SemanticsProperties

/**
 * Accessibility check of a Compose semantics tree at the `report` level of `.ui-quality.yml`:
 * findings are printed as `A11Y|...` lines and never fail a test.
 *
 * Checks: every clickable node has a name (text or content description) and every clickable node
 * is at least 48dp wide and high.
 */
object UiAccessibility {

    /**
     * Result of a check.
     *
     * @property unnamedClickables clickable nodes without text or content description.
     * @property smallTargets clickable nodes smaller than 48dp in width or height.
     */
    data class Report(val unnamedClickables: Int, val smallTargets: Int) {
        /** Total number of violations. */
        val violations: Int get() = unnamedClickables + smallTargets
    }

    /**
     * Checks a semantics tree and prints the findings.
     *
     * @param root merged semantics root node.
     * @param density pixels per dp of the rendered tree.
     * @param label label printed with the findings (screen or component, state).
     * @return counts of violations.
     */
    fun check(root: SemanticsNode, density: Float, label: String): Report {
        var unnamed = 0
        var small = 0
        fun visit(node: SemanticsNode) {
            val config = node.config
            if (config.contains(SemanticsActions.OnClick)) {
                val named = config.contains(SemanticsProperties.ContentDescription) ||
                        config.contains(SemanticsProperties.Text)
                if (!named) unnamed++
                val widthDp = node.size.width / density
                val heightDp = node.size.height / density
                if (widthDp < MIN_TARGET_DP || heightDp < MIN_TARGET_DP) small++
            }
            node.children.forEach { visit(it) }
        }
        visit(root)
        val report = Report(unnamed, small)
        println("A11Y|$label|unnamed clickables=$unnamed|touch targets below 48dp=$small")
        return report
    }

    private const val MIN_TARGET_DP = 48f
}
