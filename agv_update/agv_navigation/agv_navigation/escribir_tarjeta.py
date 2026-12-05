#!/usr/bin/env python3
"""
ESCRIBIR UNA TARJETA RFID (MFRC522) — 3-dic

Graba un texto en el bloque que quieras y lo verifica leyéndolo de vuelta.
Por defecto graba la ID de la estación "STATION:02" en el bloque 4 (sector 1, bloque 0),
que es lo que lector_rfid lee para confirmar la estación.

IMPORTANTE: apaga lector_rfid antes (usan el mismo lector):
    ros2 launch agv_navigation agv_sistema.launch.py rfid:=false     (o cierra el launch)

Uso:
  python3 ~/ros2_ws/src/agv_navigation/agv_navigation/escribir_tarjeta.py
  python3 .../escribir_tarjeta.py --texto STATION:03
  python3 .../escribir_tarjeta.py --texto "BOX:00 GOOD:000" --sector 2 --bloque 0     (inventario en cero)
  python3 .../escribir_tarjeta.py --leer --sector 2 --bloque 0                         (solo leer)

Bloques: sector S tiene los bloques 4*S, 4*S+1, 4*S+2 para datos (el 4*S+3 son las llaves: NO se toca).
Máximo 16 caracteres por bloque.
"""
import argparse
import sys
import time

try:
    from agv_navigation import MFRC522
except ImportError:
    import MFRC522

KEY = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]


def bloque_absoluto(sector, bloque):
    if not (0 <= bloque <= 2):
        raise ValueError('--bloque va de 0 a 2 dentro del sector (el 3 son las llaves)')
    b = 4 * sector + bloque
    if b == 0:
        raise ValueError('El bloque 0 del sector 0 es de fábrica (UID): no se puede escribir')
    return b


class Tarjeta:
    def __init__(self, bus=12, dev=0):
        self.R = MFRC522.MFRC522(bus=bus, dev=dev)
        if not hasattr(self.R, 'MFRC522_Write'):
            raise RuntimeError('Tu librería MFRC522 no tiene MFRC522_Write(): mándale a Claude tu MFRC522.py')

    def esperar(self, timeout=15.0):
        R = self.R
        t0 = time.time()
        while time.time() - t0 < timeout:
            st, _ = R.MFRC522_Request(R.PICC_REQALL)
            if st == R.MI_OK:
                st, uid = R.MFRC522_Anticoll1()
                if st == R.MI_OK and len(uid) >= 5 and R.MFRC522_PcdSelect1(uid) == 1:
                    return uid
            R.MFRC522_Read(0)
            time.sleep(0.05)
        return None

    def leer(self, uid, bloque):
        R = self.R
        ok = R.MFRC522_Auth(R.PICC_AUTHENT1A, bloque, KEY, uid) == R.MI_OK
        data = R.MFRC522_Read(bloque) if ok else None
        R.MFRC522_StopCrypto1()
        if data and len(data) == 16:
            return ''.join(chr(b) for b in bytes(data).rstrip(b'\x00') if 32 <= b < 127)
        return None

    def escribir(self, uid, bloque, texto):
        datos = list(texto.encode('ascii', 'replace')[:16].ljust(16, b'\x00'))
        R = self.R
        # Después de una lectura la tarjeta queda 'autenticada' y no acepta otra autenticación:
        # se vuelve a seleccionar (esperar() la reinicia) antes de escribir.
        uid = self.esperar(3.0) or uid
        if R.MFRC522_Auth(R.PICC_AUTHENT1A, bloque, KEY, uid) != R.MI_OK:
            R.MFRC522_StopCrypto1()
            return False, 'no se pudo autenticar el bloque (¿llave distinta de FF FF FF FF FF FF?)'
        R.MFRC522_Write(bloque, datos)
        R.MFRC522_StopCrypto1()
        time.sleep(0.05)
        # verificación: se vuelve a seleccionar y se lee
        uid2 = self.esperar(2.0) or uid
        leido = self.leer(uid2, bloque)
        if leido == texto.strip('\x00'):
            return True, leido
        return False, f'verificación falló: quedó "{leido}"'


def uid_str(uid):
    return ''.join(f'{b:02x}' for b in uid[:4]) if uid else 'N/A'


def main():
    ap = argparse.ArgumentParser(description='Escribe/lee un bloque de una tarjeta RFID')
    ap.add_argument('--texto', default='STATION:02', help='texto a grabar (máx. 16 caracteres)')
    ap.add_argument('--sector', type=int, default=1)
    ap.add_argument('--bloque', type=int, default=0, help='bloque dentro del sector (0-2)')
    ap.add_argument('--leer', action='store_true', help='solo leer, no escribir')
    ap.add_argument('--spi_bus', type=int, default=12)
    ap.add_argument('--spi_dev', type=int, default=0)
    a = ap.parse_args()

    if len(a.texto) > 16:
        sys.exit(f'El texto tiene {len(a.texto)} caracteres; el máximo es 16.')
    try:
        b = bloque_absoluto(a.sector, a.bloque)
        t = Tarjeta(a.spi_bus, a.spi_dev)
    except (ValueError, RuntimeError) as e:
        sys.exit(str(e))

    print(f'\nAcerca la tarjeta al lector (sector {a.sector}, bloque {a.bloque} = bloque {b})...')
    uid = t.esperar(20.0)
    if uid is None:
        sys.exit('No se detectó tarjeta en 20 s.')
    antes = t.leer(uid, b)
    print(f'  Tarjeta UID {uid_str(uid)} | bloque {b} ahora: "{antes}"')
    if a.leer:
        return
    ok, info = t.escribir(uid, b, a.texto)
    if ok:
        print(f'  ✓ ESCRITO y verificado: "{info}" en el bloque {b}\n')
    else:
        sys.exit(f'  ✗ No se pudo escribir: {info}\n')


if __name__ == '__main__':
    main()
