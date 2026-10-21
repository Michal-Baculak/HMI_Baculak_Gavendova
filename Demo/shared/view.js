"use strict";
function createNavigationView(canvas) {
    const context = canvas.getContext("2d");
    const scale = canvas.width / 12;
function drawCostmap(obstacles, settings) {
        context.fillStyle = "#13212c";
        context.fillRect(0, 0, canvas.width, canvas.height);
        const cell = 6;
        for (let px = 0; px < canvas.width; px += cell) {
            for (let py = 0; py < canvas.height; py += cell) {
                const value = Navigation.cost((px + cell / 2) / scale, 8 - (py + cell / 2) / scale, obstacles, settings);
                if (value === 0) continue;
                context.fillStyle = value === 1 ? "#7c3940" : `rgba(235,155,51,${0.08 + value * 0.5})`;
                context.fillRect(px, py, cell, cell);
            }
        }
        context.strokeStyle = "#34444e";
        context.lineWidth = 1;
        for (let x = 0; x <= 12; x++) {
            context.beginPath(); context.moveTo(x * scale, 0); context.lineTo(x * scale, canvas.height); context.stroke();
        }
        for (let y = 0; y <= 8; y++) {
            context.beginPath(); context.moveTo(0, y * scale); context.lineTo(canvas.width, y * scale); context.stroke();
        }
        // Draw the initial-speed threshold as contour samples, independent of map colors.
        const limit = Navigation.tolerance(settings.initialSpeed, settings);
        const gap = Math.min(settings.inflation, -Math.log(limit) / settings.decay);
        const boundary = settings.radius + settings.margin + gap;
        context.fillStyle = "#ffca68";
        for (let px = 0; px < canvas.width; px += 4) {
            for (let py = 0; py < canvas.height; py += 4) {
                const distance = Navigation.clearance(px / scale, 8 - py / scale, obstacles);
                if (Math.abs(distance - boundary) < 0.022) context.fillRect(px, py, 2, 2);
            }
        }
        for (const box of obstacles) {
            context.fillStyle = "#071017";
            context.fillRect(box.x * scale, (8 - box.y - box.h) * scale, box.w * scale, box.h * scale);
        }
        context.font = "12px system-ui";
        context.fillStyle = "#c4d1d9";
        for (let x = 1; x < 12; x++) context.fillText(x + " m", x * scale + 4, canvas.height - 8);
    }

    function drawPath(path, color, dashed, labels = true) {
        if (!path.length) return;
        context.strokeStyle = color;
        context.lineWidth = 3;
        context.setLineDash(dashed ? [9, 6] : []);
        context.beginPath();
        path.forEach((point, i) => {
            if (i === 0) context.moveTo(point.x * scale, (8 - point.y) * scale);
            else context.lineTo(point.x * scale, (8 - point.y) * scale);
        });
        context.stroke();
        context.setLineDash([]);
        if (!dashed && labels) {
            for (let i = 10; i < path.length; i += 10) {
                const point = path[i];
                context.fillStyle = color;
                context.beginPath(); context.arc(point.x * scale, (8 - point.y) * scale, 4, 0, Math.PI * 2); context.fill();
                context.fillText(point.v.toFixed(2), point.x * scale + 7, (8 - point.y) * scale - 7);
            }
        }
    }


    function drawRobot(state, settings) {
        context.save();
        context.translate(state.x * scale, (8 - state.y) * scale);
        context.rotate(-state.heading);
        context.fillStyle = "#dae7ee";
        context.beginPath(); context.arc(0, 0, settings.radius * scale, 0, Math.PI * 2); context.fill();
        context.strokeStyle = "#14232d"; context.lineWidth = 3;
        context.beginPath(); context.moveTo(0, 0); context.lineTo(settings.radius * scale + 10, 0); context.stroke();
        context.restore();
    }
    return {drawCostmap, drawPath, drawRobot};
}
