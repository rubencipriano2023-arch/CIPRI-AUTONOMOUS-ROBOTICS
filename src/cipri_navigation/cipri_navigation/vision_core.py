"""Processamento de imagem com OpenCV (sem dependências de ROS).

Deteta objetos vermelhos (os "alvos/obstáculos" do mundo de simulação) por segmentação HSV:
    BGR -> HSV -> duas máscaras de vermelho (o matiz dá a volta em 0/180)
        -> abertura/fecho morfológico -> contornos -> caixas delimitadoras
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from typing import List, Tuple

import cv2
import numpy as np


@dataclass
class Detection:
    x: int
    y: int
    w: int
    h: int
    area: float
    cx: float
    cy: float
    area_ratio: float     # área do objeto / área da imagem
    bearing: float        # rad, positivo = à esquerda (convenção ROS)


@dataclass
class VisionParams:
    min_area: float = 300.0
    close_area_ratio: float = 0.06
    horizontal_fov: float = 1.2
    # Limiares HSV (OpenCV: H 0..180, S 0..255, V 0..255)
    lower_red_1: Tuple[int, int, int] = (0, 120, 70)
    upper_red_1: Tuple[int, int, int] = (10, 255, 255)
    lower_red_2: Tuple[int, int, int] = (170, 120, 70)
    upper_red_2: Tuple[int, int, int] = (180, 255, 255)


REFERENCE_RESOLUTION = (640, 480)


def scale_for_resolution(params: VisionParams, width: int, height: int) -> VisionParams:
    """Ajusta min_area (definido para 640x480) à resolução real da imagem.

    Assim os mesmos parâmetros funcionam no modo normal (640x480) e no leve (320x240).
    close_area_ratio já é relativo à área da imagem, por isso não muda.
    """
    ref_w, ref_h = REFERENCE_RESOLUTION
    factor = (width * height) / float(ref_w * ref_h)
    return replace(params, min_area=params.min_area * factor)


def red_mask(bgr: np.ndarray, params: VisionParams) -> np.ndarray:
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    m1 = cv2.inRange(hsv, np.array(params.lower_red_1), np.array(params.upper_red_1))
    m2 = cv2.inRange(hsv, np.array(params.lower_red_2), np.array(params.upper_red_2))
    mask = cv2.bitwise_or(m1, m2)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    return mask


def detect_red_objects(bgr: np.ndarray, params: VisionParams) -> List[Detection]:
    """Devolve as deteções ordenadas por área (maior primeiro)."""
    h, w = bgr.shape[:2]
    mask = red_mask(bgr, params)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    detections: List[Detection] = []
    for cnt in contours:
        area = float(cv2.contourArea(cnt))
        if area < params.min_area:
            continue
        x, y, bw, bh = cv2.boundingRect(cnt)
        m = cv2.moments(cnt)
        if m['m00'] > 0:
            cx, cy = m['m10'] / m['m00'], m['m01'] / m['m00']
        else:
            cx, cy = x + bw / 2.0, y + bh / 2.0
        # Píxel à direita do centro => ângulo negativo (à direita do robô)
        bearing = -((cx - w / 2.0) / (w / 2.0)) * (params.horizontal_fov / 2.0)
        detections.append(Detection(x, y, bw, bh, area, cx, cy, area / float(w * h), bearing))

    detections.sort(key=lambda d: d.area, reverse=True)
    return detections


def is_close(detection: Detection, params: VisionParams) -> bool:
    return detection.area_ratio >= params.close_area_ratio


def draw_detections(bgr: np.ndarray, detections: List[Detection], params: VisionParams) -> np.ndarray:
    """Desenha as caixas e informação sobre a imagem (para o tópico de debug)."""
    out = bgr.copy()
    h, w = out.shape[:2]
    cv2.line(out, (w // 2, 0), (w // 2, h), (255, 255, 0), 1)
    for d in detections:
        close = is_close(d, params)
        color = (0, 0, 255) if close else (0, 255, 0)
        cv2.rectangle(out, (d.x, d.y), (d.x + d.w, d.y + d.h), color, 2)
        cv2.circle(out, (int(d.cx), int(d.cy)), 4, color, -1)
        label = f"{'PERTO' if close else 'alvo'} {d.area_ratio * 100:.1f}% {np.degrees(d.bearing):+.0f}deg"
        cv2.putText(out, label, (d.x, max(15, d.y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
    status = f'CIPRI vision | detecoes: {len(detections)}'
    cv2.putText(out, status, (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
    return out
