from pymavlink import mavutil

altitudeTeste = 5  # Altitude de decolagem em metros

def main():
    mavlink = mavutil.mavlink_connection('tcp:127.0.0.1:5762')
    mavlink.wait_heartbeat()
    mavlinkHeartbeat = mavlink.recv_match(type='HEARTBEAT', blocking=True)
    print("Conexão mavlink estabelecida (address %s heartbeat %u)" % (mavlink.address, mavlinkHeartbeat.type))

    mavlink.set_mode_apm('GUIDED')
    print("Modo de voo alterado para GUIDED")

    mavlink.arducopter_arm()
    mavlink.motors_armed_wait()
    print("Motores armados")

    # Comando de decolagem para 10 metros de altitude
    mavlink.mav.command_long_send(
        mavlink.target_system,
        mavlink.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0,              # confirmacão
        0, 0, 0, 0,     # params 1-4 (não usados)
        0, 0,           # params 5-6 (não usados)
        altitudeTeste   # altitude de decolagem
    )
    print("Comando de decolagem enviado")

    # Check altitude atual
    while True:
        print("Verificando altitude atual...")
        msg = mavlink.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
        altitudeAtual = msg.relative_alt / 1000.0  # Altitude em metros
        print("Altitude atual: %.2f m" % altitudeAtual)
        if altitudeAtual >= altitudeTeste - 0.5:  # Verifica se atingiu a altitude de decolagem
            print("Altitude de decolagem atingida")
            break

    # Comando de pouso
    mavlink.mav.command_long_send(
        mavlink.target_system,
        mavlink.target_component,
        mavutil.mavlink.MAV_CMD_NAV_LAND,
        0,              # confirmação
        0, 0, 0, 0,     # params 1-4 (não usados)
        0, 0,           # params 5-6 (não usados)
        0               # altitude de pouso (usar a altitude atual)
    )
    print("Comando de pouso enviado")

    while True:
        msg = mavlink.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
        altitudeAtual = msg.relative_alt / 1000.0  # Altitude em metros
        print("Altitude atual: %.2f m" % altitudeAtual)
        if altitudeAtual <= 0.5:  # Verifica se o drone pousou
            print("Drone pousado")
            break

if __name__ == "__main__":
    main()