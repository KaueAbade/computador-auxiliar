import cv2
import numpy as np
from enum import Enum

class CameraDevice(str, Enum):
    GSTREAMER = "gstreamer"
    PICAMERA = "picamera"

class Camera:
    def __init__(self, device: CameraDevice | str = CameraDevice.PICAMERA, connection_string=None):
        """
        Inicializa uma instância de Camera selecionando e configurando o dispositivo
        de câmera especificado (PICAMERA ou GSTREAMER). Trata a validação do dispositivo,
        configura a conexão da câmera (incluindo stream de rede para GSTREAMER) e tenta
        carregar os parâmetros de calibração da câmera a partir de arquivos locais.

        Recebe:
        - device: O tipo de dispositivo de câmera a ser usado (CameraDevice ou string).
        - connection_string: String de conexão para câmeras de rede (ex: 'IP:PORTA'), necessária para GSTREAMER.

        Levanta:
        - CameraUnsupported: Se o tipo de câmera especificado não for suportado ou se a string de conexão for inválida para GSTREAMER.
        - CameraUnavailable: Se a câmera não puder ser acessada ou se o stream de rede não puder ser aberto.
        - CameraError: Para outros erros relacionados à câmera.
        """
        self.camera = None
        self.device = None
        self.mtx = None
        self.dist = None

        try:
            self.device = CameraDevice(device)
        except ValueError as exc:
            supported = ", ".join(item.value for item in CameraDevice)
            raise CameraUnsupported(f"Camera não suportada: '{device}'. Suportadas: {supported}.") from exc

        match self.device:
            case CameraDevice.PICAMERA:
                from picamera2 import Picamera2

                self.camera = Picamera2()
                self.config = self.camera.create_video_configuration(main={"size": (2304, 1296)}) # create_video_configuration e não create_still_configuration para não utilizar a melhor qualidade da camera e pesar muito o opencv2
                self.camera.configure(self.config)
                self.camera.start()

            case CameraDevice.GSTREAMER:
                if connection_string is None:
                    raise CameraUnsupported("Câmera de rede requer uma string de conexão (ex: 'IP:PORTA').")

                connection_parts = connection_string.split(":")
                if len(connection_parts) != 2:
                    raise CameraUnsupported("Formato de conexão inválido. Use 'IP:PORTA', por exemplo '127.0.0.1:5600'.")

                host, port_text = connection_parts[0], connection_parts[1]
                try:
                    port = int(port_text)
                except ValueError as exc:
                    raise CameraUnsupported("Porta inválida na string de conexão da câmera.")
                
                gst_pipeline = (f'udpsrc address={host} port={port} caps = "application/x-rtp, media=(string)video, clock-rate=(int)90000, encoding-name=(string)H264"'
                    ' ! rtph264depay'
                    ' ! avdec_h264'
                    ' ! videoconvert'
                    ' ! appsink')
                self.camera = cv2.VideoCapture(gst_pipeline, cv2.CAP_GSTREAMER)
                if self.camera is None or not self.camera.isOpened():
                    raise CameraUnavailable(f"Não foi possível abrir stream de rede em {connection_string}.")
                
        try:
            self.mtx = np.loadtxt('./parameters/mtx.csv', delimiter=',')
            self.dist = np.loadtxt('./parameters/dist.csv', delimiter=',')
        except FileNotFoundError:
            pass

    def __del__(self):
        """ Fecha a conexão da câmera ao destruir a instância de Camera """
        if self.camera is not None:
            match self.device:
                case CameraDevice.PICAMERA:
                    self.camera.stop()

                case CameraDevice.GSTREAMER:
                    self.camera.release()

    def capture_array(self):
        """
        Dispõe de um array de imagem capturado do dispositivo de câmera, aplicando
        correção de distorção se os parâmetros de calibração estiverem disponíveis.

        Retorna:
        - Um array de imagem (numpy.ndarray) capturado da câmera, corrigido para distorção se possível.

        Levanta:
        - CameraUnavailable: Se a câmera não puder ser acessada ou se o frame capturado for inválido.
        - CameraError: Para outros erros relacionados à captura de imagem.
        """
        match self.device:
            case CameraDevice.PICAMERA:
                distorted_array = self.camera.capture_array()
                distorted_array = cv2.cvtColor(distorted_array, cv2.COLOR_RGB2BGR)

            case CameraDevice.GSTREAMER:
                ok, distorted_array = self.camera.read()
                if not ok or distorted_array is None:
                    raise CameraUnavailable("Não foi possível capturar frame da câmera.")

        if (self.mtx is not None) and (self.dist is not None):
            undistorted_array = cv2.undistort(distorted_array, self.mtx, self.dist, None, None)
            return undistorted_array

        else:
            return distorted_array
        
class CameraError(Exception):
    """ Erro base para operações da câmera. """
    def __init__(self, msg="Erro na câmera"):
        super().__init__(msg)

class CameraUnavailable(CameraError):
    """ Erro ao tentar conectar ou se comunicar com a câmera. """
    def __init__(self, msg="Câmera indisponível"):
        super().__init__(msg)

class CameraUnsupported(CameraError):
    """ Erro ao tentar conectar ou se comunicar com a câmera. """
    def __init__(self, msg="Câmera não suportada"):
        super().__init__(msg)
