package com.example.mycobot320controller.sensor

import kotlin.math.abs

data class OpticalFlowResult(
    val dxPixels: Float = 0f,
    val dyPixels: Float = 0f,
    val divergence: Float = 0f,
    val confidence: Float = 0f
)

/**
 * Lightweight multi-patch Sum-of-Absolute-Differences (SAD) optical flow estimator for small
 * grayscale grids (e.g. 64x48). Computes median 2D image shift (dx, dy) and radial divergence
 * (for forward/backward depth motion) with sub-millisecond CPU cost.
 */
object OpticalFlowEstimator {

    fun estimate(
        prev: ByteArray,
        curr: ByteArray,
        width: Int,
        height: Int,
        patchRadius: Int = 4,
        searchRadius: Int = 5
    ): OpticalFlowResult {
        val expectedSize = width * height
        if (prev.size < expectedSize || curr.size < expectedSize) return OpticalFlowResult()
        val margin = patchRadius + searchRadius + 1
        if (width <= margin * 2 + 4 || height <= margin * 2 + 4) return OpticalFlowResult()

        // 3x3 grid of sample centers inside the safe interior
        val xs = intArrayOf(
            margin + (width - 2 * margin) / 6,
            width / 2,
            width - margin - (width - 2 * margin) / 6
        )
        val ys = intArrayOf(
            margin + (height - 2 * margin) / 6,
            height / 2,
            height - margin - (height - 2 * margin) / 6
        )

        val dxs = ArrayList<Float>(9)
        val dys = ArrayList<Float>(9)
        val patchResults = ArrayList<Triple<Int, Int, Pair<Float, Float>>>(9)

        for (cy in ys) {
            for (cx in xs) {
                if (!hasEnoughTexture(prev, width, cx, cy, patchRadius)) continue
                val (bestDx, bestDy) = matchPatch(prev, curr, width, cx, cy, patchRadius, searchRadius)
                dxs.add(bestDx)
                dys.add(bestDy)
                patchResults.add(Triple(cx, cy, Pair(bestDx, bestDy)))
            }
        }

        if (dxs.isEmpty()) return OpticalFlowResult()

        val medDx = median(dxs)
        val medDy = median(dys)

        // Radial divergence relative to image center detects zoom-in (moving forward) / zoom-out
        val centerX = width * 0.5f
        val centerY = height * 0.5f
        var divNum = 0f
        var divDen = 0f
        for ((cx, cy, flow) in patchResults) {
            val rx = cx - centerX
            val ry = cy - centerY
            val rSq = rx * rx + ry * ry
            if (rSq < 9f) continue
            val resDx = flow.first - medDx
            val resDy = flow.second - medDy
            divNum += resDx * rx + resDy * ry
            divDen += rSq
        }
        val divergence = if (divDen > 1f) (divNum / divDen) else 0f
        val confidence = (dxs.size / 9f).coerceIn(0f, 1f)

        return OpticalFlowResult(
            dxPixels = medDx,
            dyPixels = medDy,
            divergence = divergence,
            confidence = confidence
        )
    }

    private fun hasEnoughTexture(
        img: ByteArray,
        width: Int,
        cx: Int,
        cy: Int,
        radius: Int
    ): Boolean {
        var minV = 255
        var maxV = 0
        for (dy in -radius..radius step 2) {
            val row = (cy + dy) * width
            for (dx in -radius..radius step 2) {
                val v = img[row + cx + dx].toInt() and 0xFF
                if (v < minV) minV = v
                if (v > maxV) maxV = v
            }
        }
        return (maxV - minV) >= 14
    }

    private fun matchPatch(
        prev: ByteArray,
        curr: ByteArray,
        width: Int,
        cx: Int,
        cy: Int,
        patchRadius: Int,
        searchRadius: Int
    ): Pair<Float, Float> {
        var bestDx = 0
        var bestDy = 0
        var bestCost = Int.MAX_VALUE

        for (sy in -searchRadius..searchRadius) {
            for (sx in -searchRadius..searchRadius) {
                var cost = 0
                for (py in -patchRadius..patchRadius step 2) {
                    val prevRow = (cy + py) * width
                    val currRow = (cy + py + sy) * width
                    for (px in -patchRadius..patchRadius step 2) {
                        val pVal = prev[prevRow + cx + px].toInt() and 0xFF
                        val cVal = curr[currRow + cx + px + sx].toInt() and 0xFF
                        cost += abs(pVal - cVal)
                    }
                }
                if (cost < bestCost) {
                    bestCost = cost
                    bestDx = sx
                    bestDy = sy
                }
            }
        }
        return Pair(bestDx.toFloat(), bestDy.toFloat())
    }

    private fun median(values: List<Float>): Float {
        val sorted = values.sorted()
        val mid = sorted.size / 2
        return if (sorted.size % 2 == 1) {
            sorted[mid]
        } else {
            (sorted[mid - 1] + sorted[mid]) * 0.5f
        }
    }
}
