from pymavlink import mavutil
from enum import StrEnum
from math import isclose
from time import time
from socket import gaierror as socket_gaierror
from socket import timeout as socket_timeout
from socket import error as socket_error
from types import SimpleNamespace

class Drone:
    default_timeout = 30  # Timeout padrão para operações, em segundos
    def __init__(self, connection_string, baud=115200, source_system=255):
        """
        Inicializa uma instância de Drone estabelecendo uma conexão MAVLink usando e espera
        por um heartbeat e configura o mapeamento de modos de voo se disponível.
        
        Recebe:
        - connection_string: string de conexão para o drone (ex: "tcp:IP:PORTA", "udp:IP:PORTA" ou "serial:DEVICE")
        - baud: taxa de transmissão para conexões seriais (padrão: 115200)
        - source_system: ID do sistema de origem para mensagens MAVLink (padrão: 255)

        Levanta:
        - DroneError: para erros de socket ou falhas gerais na conexão.
        - DroneTimeout: se a conexão ou o heartbeat não forem estabelecidos dentro do timeout.
        """
        try:
            self.connection = mavutil.mavlink_connection(connection_string, baud, source_system)
            self.connection.wait_heartbeat()
        except socket_timeout as e:
            raise DroneTimeout(f"Timeout ao tentar conectar ao drone: {e}")
        except (socket_gaierror, socket_error) as e:
            raise DroneError(f"Erro de socket ao tentar conectar ao drone: {e}")
        except Exception as e:
            raise DroneError(f"Falha ao conectar ao drone: {e}")

        """ Grava as informações pertinentes do drone para uso posterior """
        self.info = SimpleNamespace(
            target_system=self.connection.target_system,
            target_component=self.connection.target_component,
            connection_string=connection_string
        )

        self.mode_mapping = self.connection.mode_mapping()
        if self.mode_mapping:
            self.mode = StrEnum("Mode", {k: k for k in self.mode_mapping.keys()})

        """ Solicita o envio de streams de dados de posição do drone """
        self.connection.mav.request_data_stream_send(
            self.info.target_system,
            self.info.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_POSITION,
            10,     # Taxa de atualização em Hz
            1       # Iniciar o stream
        )

    def __del__(self):
        """ Fecha a conexão MAVLink ao destruir a instância do Drone """
        if hasattr(self, 'connection') and self.connection:
            self.connection.close()

    def get_info(self):
        """
        Dispões as informações do drone armazenadas no objeto.

        Retorna:
        - drone.info: Um objeto SimpleNamespace com os seguintes atributos:
            - target_system: ID do sistema de destino do drone
            - target_component: ID do componente de destino do drone
            - connection_string: string de conexão usada para se conectar ao drone
        """
        return self.info

    def arm(self, timeout=default_timeout):
        """
        Envia um comando de Arm para o drone e espera um timeout em segundos ou até que os
        motores sejam armados.

        Recebe:
        - timeout: tempo máximo para aguardar os motores armarem, em segundos (padrão: 30)

        Levanta:
        - CommandRejected: se o comando de armamento for rejeitado pelo drone.
        - DroneTimeout: se os motores não forem armados dentro do timeout.
        """

        """ Retorna imediatamente se os motores já estiverem armados """
        if self.connection.motors_armed():
            return

        self.connection.arducopter_arm()
        msg = self.connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=timeout)
        if msg is None:
            raise DroneTimeout("Timeout excedido ao aguardar confirmação de recebimento do comando de armamento")
        
        if msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
            raise CommandRejected("Comando de armamento rejeitado")

        """ Espera até que os motores estejam armados ou até que o timeout seja atingido """
        start_time = time()
        while time() < start_time + timeout:
            _ = self.connection.wait_heartbeat()
            if self.connection.motors_armed():
                return
            
        raise DroneTimeout("Timeout excedido ao tentar armar os motores")
    
    def disarm(self, timeout=default_timeout):
        """
        Envia um comando de Disarm para o drone e espera um timeout em segundos ou até que os
        motores sejam desarmados.

        Recebe:
        - timeout: tempo máximo para aguardar os motores desarmarem, em segundos (padrão: 30)

        Levanta:
        - CommandRejected: se o comando de desarmamento for rejeitado pelo drone.
        - DroneTimeout: se os motores não forem desarmados dentro do timeout.
        """

        """ Retorna imediatamente se os motores já estiverem desarmados """
        if not self.connection.motors_armed():
            return

        self.connection.arducopter_disarm()
        msg = self.connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=timeout)
        if msg is None:
            raise DroneTimeout("Timeout excedido ao aguardar confirmação de recebimento do comando de desarmamento")
        
        if msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
            raise CommandRejected("Comando de desarmamento rejeitado")

        """ Espera até que os motores estejam desarmados ou até que o timeout seja atingido """
        start_time = time()
        while time() < start_time + timeout:
            _ = self.connection.wait_heartbeat()
            if not self.connection.motors_armed():
                return
            
        raise DroneTimeout("Timeout excedido ao tentar desarmar os motores")

    def get_mode(self, timeout=default_timeout):
        """
        Obtém o modo de voo atual do drone, aguardando uma mensagem de heartbeat dentro do timeout especificado.

        Recebe:
        - timeout: tempo máximo para aguardar a mensagem de heartbeat, em segundos (padrão: 30)

        Retorna:
        - mode: string representando o modo de voo atual do drone (ex: Drone.mode.GUIDED, Drone.mode.STABILIZE, etc.)

        Levanta:
        - DroneTimeout: se o timeout for excedido ao aguardar a mensagem de heartbeat ou se a resposta for inesperada.
        """
        start_time = time()
        while time() - start_time < timeout:
            msg = self.connection.recv_match(type='HEARTBEAT', blocking=True, timeout=timeout)
            if msg and self.mode_mapping and msg.custom_mode in self.mode_mapping.values():
                for mode_name, mode_value in self.mode_mapping.items():
                    if mode_value == msg.custom_mode:
                        return mode_name

        raise DroneTimeout("Timeout excedido ao aguardar modo de voo do drone")

    def set_mode(self, mode, timeout=default_timeout):
        """
        Envia um comando para alterar o modo de voo do drone e aguarda a confirmação
        via mensagem de heartbeat.
        
        Recebe:
        - mode: string representando o modo de voo desejado (ex: Drone.mode.GUIDED, Drone.mode.STABILIZE, etc.)
        - timeout: tempo máximo para aguardar a confirmação do modo via heartbeat, em segundos (padrão: 30)

        Levanta:
        - NotArmed: se os motores não estiverem armados.
        - BadMode: se o modo for desconhecido.
        - DroneTimeout: se o timeout for excedido.
        """

        """ Verifica se o drone já está no modo desejado e retorna imediatamente se for o caso """
        if self.get_mode() == mode:
            return

        """ Verifica se os motores estão armados antes de tentar alterar o modo de voo """
        if not self.connection.motors_armed():
            raise NotArmed()

        """ Verifica se o modo solicitado é válido """
        if self.mode_mapping is None or mode not in self.mode_mapping:
            raise BadMode(mode)
        
        """ Envia o comando para alterar o modo de voo do drone e verifica o recebimento do comando """
        self.connection.set_mode(mode)
        msg = self.connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=timeout)
        if msg is None:
            raise DroneTimeout("Timeout excedido ao aguardar confirmação de recebimento do comando de modo")
        
        if msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
            raise CommandRejected("Comando de modo rejeitado")

        """ Aguarda o HEARTBEAT e verifica se o campo custom_mode corresponde ao modo solicitado """
        start_time = time()
        while time() - start_time < timeout:
            remaining_time = timeout - (time() - start_time)
            if self.get_mode(timeout=remaining_time) == mode:
                return

        raise DroneTimeout("Timeout excedido ao definir modo para %s" % mode)
    
    def takeoff(self, target_altitude, timeout=default_timeout):
        """
        Envia um comando de decolagem para o drone com uma altitude desejada e aguarda uma confirmação,
        mas não espera até que a altitude seja atingida.

        Recebe:
        - target_altitude: altitude desejada para decolagem em metros
        - timeout: tempo máximo para aguardar a confirmação do comando de decolagem, em segundos (padrão: 30)

        Levanta:
        - NotArmed: se os motores não estiverem armados.
        - DroneTimeout: se o timeout for excedido.
        - CommandRejected: se o comando for rejeitado.
        - UnexpectedResponse: se a resposta for inesperada.
        """

        """ Verifica se os motores estão armados antes de enviar o comando de decolagem """
        if not self.connection.motors_armed():
            raise NotArmed()
        
        """ Envia o comando de decolagem com a altitude desejada """
        self.connection.mav.command_long_send(
            self.info.target_system,
            self.info.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,                  # confirmação
            0, 0, 0, 0, 0, 0,   # params 1-6: não utilizados
            target_altitude     # param 7: altitude de decolagem
        )

        """ Verifica se o drone aceitou o comando de decolagem """
        msg = self.connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=timeout)
        if msg is None:
            raise DroneTimeout("Timeout excedido ao aguardar confirmação de decolagem")
        
        if msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
            raise CommandRejected("Comando de decolagem rejeitado")

        if msg.command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
            return
        
        raise UnexpectedResponse("ACK inesperado para comando %d" % msg.command)

    def land(self, timeout=default_timeout):
        """
        Envia um comando de pouso para o drone e aguarde uma confirmação, este metodo não aguarda
        o drone pousar completamente.

        Recebe:
        - timeout: tempo máximo para aguardar a confirmação do comando de pouso, em segundos

        Levanta:
        - NotArmed: se os motores não estiverem armados.
        - CommandRejected: se o comando for rejeitado.
        - DroneTimeout: se o timeout for excedido.
        """

        """ Verifica se o drone já está no modo LAND e retorna imediatamente se for o caso """
        if self.get_mode() == self.mode.LAND:
            return

        """ Verifica se os motores estão armados antes de enviar o comando de pouso """
        if not self.connection.motors_armed():
            raise NotArmed()
        
        """ Envia o comando de pouso para o drone """
        self.connection.mav.command_long_send(
            self.info.target_system,
            self.info.target_component,
            mavutil.mavlink.MAV_CMD_NAV_LAND,
            0,                      # confirmação
            0, 0, 0, 0, 0, 0, 0     # params 1-7: não utilizados
        )

        """
        Verifica se o comando de pouso foi aceito dentro do timeout especificado
        mas não espera até que o drone pouse completamente, apenas verifica se o comando foi aceito
        """
        msg = self.connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=timeout)
        if msg is None:
            raise DroneTimeout("Timeout excedido ao aguardar confirmação de pouso")

        if msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
            raise CommandRejected("Comando de pouso rejeitado")

        if msg.command == mavutil.mavlink.MAV_CMD_NAV_LAND:
            return

        raise UnexpectedResponse("ACK inesperado para comando %d" % msg.command)
    
    def return_to_launch(self, timeout=default_timeout):
        """
        Envia um comando de retorno ao local de lançamento (RTL) para o drone e aguarda uma confirmação,
        este método não aguarda o drone retornar.

        Recebe:
        - timeout: tempo máximo para aguardar a confirmação do comando de RTL, em segundos

        Levanta:
        - NotArmed: se os motores não estiverem armados.
        - CommandRejected: se o comando for rejeitado.
        - DroneTimeout: se o timeout for excedido.
        """

        """ Verifica se os motores estão armados antes de enviar o comando de RTL """
        if not self.connection.motors_armed():
            raise NotArmed()
        
        """ Envia o comando de RTL para o drone """
        self.connection.set_mode_rtl()

        """
        Verifica se o comando de RTL foi aceito dentro do timeout especificado
        mas não espera até que o drone retorne completamente, apenas verifica se o comando foi aceito
        """
        msg = self.connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=timeout)
        if msg is None:
            raise DroneTimeout("Timeout excedido ao aguardar confirmação de retorno ao local de lançamento")

        if msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
            raise CommandRejected("Comando de retorno ao local de lançamento rejeitado")

        if msg.command == mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH:
            return

        raise UnexpectedResponse("ACK inesperado para comando %d" % msg.command)
    
    def get_altitude(self, timeout=default_timeout):
        """
        Obtém a altitude atual do drone em metros, aguardando uma mensagem GLOBAL_POSITION_INT dentro do timeout especificado.
        
        Recebe:
        - timeout: tempo máximo para aguardar a mensagem de altitude, em segundos (padrão: 30)

        Retorna:
        - altitude: altitude atual do drone em metros

        Levanta:
        - DroneTimeout: se o timeout for excedido ao aguardar a mensagem de altitude ou se a resposta for inesperada.
        """
        msg = self.connection.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=timeout)
        if msg is None:
            raise DroneTimeout("Timeout excedido ao aguardar altitude do drone")
        
        return msg.relative_alt / 1000.0

    def await_altitude(self, target_altitude, tolerance=0.1, timeout=default_timeout):
        """
        Aguarda até que o drone atinja a altitude alvo dentro de uma tolerância especificada, ou até que o timeout seja excedido.
        Recebe:
        - target_altitude: altitude alvo em metros que o drone deve atingir
        - tolerance: tolerância em metros para considerar que a altitude alvo foi atingida (padrão: 0.1)
        - timeout: tempo máximo para aguardar o drone atingir a altitude alvo, em segundos (padrão: 30)

        Levanta:
        - DroneTimeout: se o timeout for excedido antes do drone atingir a altitude alvo dentro da tolerância especificada.
        """
        start_time = time()
        while time() - start_time < timeout:
            remaining_time = timeout - (time() - start_time)
            altitude = self.get_altitude(timeout=remaining_time)
            if isclose(altitude, target_altitude, abs_tol=tolerance):
                return

        raise DroneTimeout("Timeout excedido ao aguardar a altitude de %d metros" % target_altitude)
    
class DroneError(Exception):
    """Erro base para operações do drone."""
    def __init__(self, msg="Erro no drone"):
        super().__init__(msg)

class DroneTimeout(DroneError):
    """Timeout excedido durante uma operação do drone."""
    def __init__(self, msg="Timeout excedido"):
        super().__init__(msg)

class CommandRejected(DroneError):
    """Comando rejeitado pelo drone."""
    def __init__(self, msg="Comando rejeitado pelo drone"):
        super().__init__(msg)

class BadMode(DroneError):
    """Modo de voo desconhecido."""
    def __init__(self, mode=""):
        super().__init__(f"Modo de voo desconhecido: {mode}" if mode else "Modo de voo desconhecido")

class NotArmed(DroneError):
    """O drone deve estar armado para executar esta ação."""
    def __init__(self, msg="O drone deve estar armado para executar esta ação"):
        super().__init__(msg)

class UnexpectedResponse(DroneError):
    """Resposta inesperada do drone."""
    def __init__(self, msg="Resposta inesperada do drone"):
        super().__init__(msg)