"""Deteccion simple de fruto de cacao (naranja) en la camara frontal. Solo numpy."""
import numpy as np


def count_fruit_pixels(height, width, step, encoding, data, roi=(0.3, 0.7)):
    """Cuenta pixeles color mazorca en la franja central de la imagen.

    La mazorca del modelo es naranja (~RGB 217,140,26); el tronco es cafe (mas
    azul relativo) y las hojas verdes, asi que se separan por razones de color.
    Es una heuristica: ajustar umbrales mirando la camara en Gazebo.
    """
    if encoding not in ('rgb8', 'bgr8'):
        return -1
    arr = np.frombuffer(bytes(data), dtype=np.uint8).reshape(height, step)
    img = arr[:, :width * 3].reshape(height, width, 3)
    if encoding == 'bgr8':
        img = img[:, :, ::-1]
    roi_img = img[:, int(width * roi[0]):int(width * roi[1])].astype(np.int16)
    r, g, b = roi_img[..., 0], roi_img[..., 1], roi_img[..., 2]
    mask = (r > 120) & (g > 0.5 * r) & (g < 0.82 * r) & (b < 0.2 * r)
    return int(mask.sum())
