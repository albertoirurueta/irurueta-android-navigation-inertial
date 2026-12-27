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

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File

class FusedFloorPlanParserTest {

    @Test
    fun parse_readsHeaderAccessPointsAndCheckpoints() {
        val plan = FusedFloorPlanParser.parse(
            "yDown=true\nfloorHeight=3.5\nAP,a,1.5,2.5,3,0.1\nAP,b,4,5,6\nCHECKPOINT,c1,7,8\n"
        )

        assertTrue(plan.mapFrame.yDown)
        assertEquals(3.5, plan.mapFrame.floorHeightMeters, 0.0)
        assertEquals(2, plan.accessPoints.size)
        val a = plan.accessPoints[0]
        assertEquals("a", a.id)
        assertEquals(1.5, a.x, 0.0)
        assertEquals(2.5, a.y, 0.0)
        assertEquals(3.0, a.z, 0.0)
        assertEquals(0.1, a.sigmaMeters!!, 0.0)
        assertNull(plan.accessPoints[1].sigmaMeters)
        assertEquals("c1", plan.checkpoints[0].id)
        assertEquals(7.0, plan.checkpoints[0].x, 0.0)
        assertEquals(8.0, plan.checkpoints[0].y, 0.0)
        assertNotNull(plan.findAccessPoint("b"))
        assertNull(plan.findAccessPoint("zzz"))
    }

    @Test
    fun parse_whenEmpty_usesDefaults() {
        val plan = FusedFloorPlanParser.parse("")

        assertFalse(plan.mapFrame.yDown)
        assertEquals(0.0, plan.mapFrame.floorHeightMeters, 0.0)
        assertTrue(plan.accessPoints.isEmpty())
        assertTrue(plan.checkpoints.isEmpty())
    }

    @Test
    fun parse_ignoresCommentsBlankLinesAndSpaces() {
        val plan = FusedFloorPlanParser.parse(
            "# comment\n\n  yDown = false  \n   # other\n AP , a , 1 , 2 , 3 \r\n"
        )

        assertEquals(1, plan.accessPoints.size)
        assertEquals("a", plan.accessPoints[0].id)
        assertEquals(3.0, plan.accessPoints[0].z, 0.0)
    }

    @Test
    fun serialize_thenParse_roundTrips() {
        val original = FusedFloorPlanParser.parse(
            "yDown=true\nfloorHeight=-2.25\nAP,a,1.1,-2.2,3.3,0.05\nAP,b,4,5,6\n" +
                "CHECKPOINT,c1,7.5,8.5\nCHECKPOINT,c2,0,0\n"
        )

        val text = FusedFloorPlanParser.serialize(original)
        val copy = FusedFloorPlanParser.parse(text)

        assertTrue(copy.mapFrame.yDown)
        assertEquals(-2.25, copy.mapFrame.floorHeightMeters, 0.0)
        assertEquals(2, copy.accessPoints.size)
        assertEquals(1.1, copy.accessPoints[0].x, 0.0)
        assertEquals(-2.2, copy.accessPoints[0].y, 0.0)
        assertEquals(0.05, copy.accessPoints[0].sigmaMeters!!, 0.0)
        assertNull(copy.accessPoints[1].sigmaMeters)
        assertEquals(listOf("c1", "c2"), copy.checkpoints.map { it.id })
        assertEquals(text, FusedFloorPlanParser.serialize(copy))
    }

    @Test
    fun parse_unitsAreMeters_valuesAreNotScaled() {
        val plan = FusedFloorPlanParser.parse("AP,a,1000.0,0.001,2.5\n")

        assertEquals(1000.0, plan.accessPoints[0].x, 0.0)
        assertEquals(0.001, plan.accessPoints[0].y, 0.0)
    }

    @Test
    fun parse_duplicateAccessPointId_reportsLine() {
        val e = assertThrows(IllegalArgumentException::class.java) {
            FusedFloorPlanParser.parse("AP,a,1,2,3\n\nAP,a,4,5,6\n")
        }

        assertTrue(e.message!!.startsWith("line 3:"))
    }

    @Test
    fun parse_duplicateCheckpointId_reportsLine() {
        val e = assertThrows(IllegalArgumentException::class.java) {
            FusedFloorPlanParser.parse("CHECKPOINT,a,1,2\nCHECKPOINT,a,4,5\n")
        }

        assertTrue(e.message!!.startsWith("line 2:"))
    }

    @Test
    fun parse_sameIdInAccessPointAndCheckpoint_isAllowed() {
        val plan = FusedFloorPlanParser.parse("AP,a,1,2,3\nCHECKPOINT,a,4,5\n")

        assertEquals(1, plan.accessPoints.size)
        assertEquals(1, plan.checkpoints.size)
    }

    @Test
    fun parse_wrongColumnCounts_reportLine() {
        assertLine("AP,a,1,2\n", 1)
        assertLine("AP,a,1,2,3,4,5\n", 1)
        assertLine("# x\nCHECKPOINT,a,1\n", 2)
        assertLine("CHECKPOINT,a,1,2,3\n", 1)
    }

    @Test
    fun parse_invalidValues_reportLine() {
        assertLine("AP,a,x,2,3\n", 1)
        assertLine("AP,a,NaN,2,3\n", 1)
        assertLine("AP,a,1,2,3,-0.1\n", 1)
        assertLine("AP,,1,2,3\n", 1)
        assertLine("yDown=maybe\n", 1)
        assertLine("floorHeight=abc\n", 1)
        assertLine("unknown=1\n", 1)
        assertLine("\nfoo,1,2\n", 2)
    }

    @Test
    fun parse_infiniteFloorHeight_isRejected() {
        assertLine("floorHeight=Infinity\n", 1)
    }

    @Test
    fun floorPlan_duplicateIds_areRejected() {
        val ap = FusedAccessPoint("a", 0.0, 0.0, 0.0)
        assertThrows(IllegalArgumentException::class.java) {
            FusedFloorPlan(accessPoints = listOf(ap, ap))
        }
        val cp = FusedCheckpoint("c", 0.0, 0.0)
        assertThrows(IllegalArgumentException::class.java) {
            FusedFloorPlan(checkpoints = listOf(cp, cp))
        }
    }

    @Test
    fun invalidIds_areRejected() {
        assertThrows(IllegalArgumentException::class.java) { FusedCheckpoint(" a", 0.0, 0.0) }
        assertThrows(IllegalArgumentException::class.java) { FusedCheckpoint("a,b", 0.0, 0.0) }
        assertThrows(IllegalArgumentException::class.java) { FusedCheckpoint("a", Double.NaN, 0.0) }
        assertThrows(IllegalArgumentException::class.java) {
            FusedAccessPoint("a", 0.0, 0.0, Double.POSITIVE_INFINITY)
        }
    }

    @Test
    fun bundledSample_parses() {
        val file = File("src/main/assets/floor_plan_sample.txt")

        val plan = FusedFloorPlanParser.parse(file.readText())

        assertEquals(4, plan.accessPoints.size)
        assertEquals(4, plan.checkpoints.size)
        assertEquals(0.1, plan.findAccessPoint("ap1")!!.sigmaMeters!!, 0.0)
    }

    @Test
    fun documentationTemplate_parsesWithSurveyUncertaintyAndLoopCheckpoint() {
        // unit tests run with the module directory as working directory
        val file = File("../docs/modules/ROOT/examples/wifi-plan-template.txt")

        val plan = FusedFloorPlanParser.parse(file.readText())

        assertEquals(4, plan.accessPoints.size)
        assertTrue(plan.accessPoints.all { it.sigmaMeters != null })
        assertTrue(plan.checkpoints.size >= 4)
        val first = plan.checkpoints.first()
        val last = plan.checkpoints.last()
        assertEquals("${first.id}-end", last.id)
        assertEquals(first.x, last.x, 0.0)
        assertEquals(first.y, last.y, 0.0)
    }

    private fun assertLine(text: String, line: Int) {
        val e = assertThrows(IllegalArgumentException::class.java) {
            FusedFloorPlanParser.parse(text)
        }
        assertTrue(e.message, e.message!!.startsWith("line $line:"))
    }
}
