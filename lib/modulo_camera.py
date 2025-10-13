import cv2
import numpy as np
from time import sleep
from picamera2 import Picamera2

class Camera:
    def __init__(self):
        self.camera = Picamera2()
        self.config = self.camera.create_video_configuration(main={"size": (2304, 1296)}) # create_video_configuration e não create_still_configuration para não utilizar a melhor qualidade da camera e pesar muito o opencv2
        self.camera.configure(self.config)
        self.camera.start()
        
        try:
            self.mtx = np.loadtxt('./parameters/mtx.csv', delimiter=',')
            self.dist = np.loadtxt('./parameters/dist.csv', delimiter=',')
        except FileNotFoundError:
            print("Erro: Parametros de calibracao não encontrados em './parameters/'.")
            self.mtx = None
            self.dist = None

        sleep(2)  # Tempo para a camera ajustar o foco

    def __del__(self):
        self.camera.stop()

    def capture_image(self, filename):
        distorted_array = self.camera.capture_array()
        distorted_array = cv2.cvtColor(distorted_array, cv2.COLOR_RGB2BGR)
        
        if (self.mtx is not None) and (self.dist is not None):
            undistorted_array = cv2.undistort(distorted_array, self.mtx, self.dist, None, None)
            cv2.imwrite(filename, undistorted_array)

        else:
            cv2.imwrite(filename, distorted_array)

    def capture_array(self):
        distorted_array = self.camera.capture_array()
        distorted_array = cv2.cvtColor(distorted_array, cv2.COLOR_RGB2BGR)

        if (self.mtx is not None) and (self.dist is not None):
            undistorted_array = cv2.undistort(distorted_array, self.mtx, self.dist, None, None)
            return undistorted_array

        else:
            return distorted_array
