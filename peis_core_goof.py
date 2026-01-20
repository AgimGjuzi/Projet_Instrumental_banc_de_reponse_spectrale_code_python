# peis_core.py
# -*- coding: utf-8 -*-
"""
PEIS core – acquisition & décodage conforme SDK BioLogic
Process 0 (t, Ewe, I) + Process 1 (impédance)

Conçu pour être appelé :
    - soit en mode console
    - soit depuis une GUI (voir peis_gui.py)

Callbacks possibles :
    - on_log(msg: str)
    - on_point(freq, zre, zim, t_eis)

Le code est volontairement très proche du script d'origine.
"""

import os
import time
from math import sqrt, atan2, degrees, radians, sin, cos
from datetime import datetime

import ctypes
from ctypes import c_uint32, c_float, c_int32

from kbio.kbio_api import KBIO_api
import kbio.kbio_types as KBIO
from kbio.c_utils import c_is_64b
from kbio.kbio_tech import (
    ECC_parm, make_ecc_parm, make_ecc_parms,
    get_experiment_data, get_info_data
)
from kbio.utils import exception_brief


# ---------------------------------------------------------------------
# 🧩 CONVERTISSEUR ECLib
# ---------------------------------------------------------------------
def init_converter(binary_path):
    dll_path = os.path.join(binary_path, "EClib64.dll" if c_is_64b else "EClib.dll")
    eclib = ctypes.WinDLL(dll_path)

    # Conversion classique (E, I, etc.)
    eclib.BL_ConvertChannelNumericIntoSingle.argtypes = [
        c_uint32,
        ctypes.POINTER(c_float),
        c_uint32
    ]
    eclib.BL_ConvertChannelNumericIntoSingle.restype = c_int32

    return eclib


def _to_uint32(x):
    """Convertit '0x....' ou numérique en int."""
    if isinstance(x, str):
        s = x.strip()
        return int(s, 16) if s.lower().startswith("0x") else int(s)
    return int(x)


def convert_numeric(num_value, channel_type, eclib):
    """
    Convertit une valeur brute (uint32, hexadécimale ou float)
    en float physique via BL_ConvertChannelNumericIntoSingle.
    """
    if isinstance(channel_type, str):
        try:
            channel_type = int(channel_type)
        except Exception:
            channel_type = 0

    if isinstance(num_value, str):
        s = num_value.strip()
        try:
            num_value = int(s, 16) if s.lower().startswith("0x") else int(s)
        except Exception:
            try:
                num_value = int(float(s))
            except Exception:
                raise TypeError(f"num_value={num_value!r} non convertible en entier")
    elif isinstance(num_value, float):
        num_value = int(num_value)
    elif not isinstance(num_value, int):
        num_value = int(num_value)

    result = c_float()
    ret = eclib.BL_ConvertChannelNumericIntoSingle(
        c_uint32(num_value),
        ctypes.byref(result),
        c_uint32(channel_type)
    )
    if ret != 0:
        raise RuntimeError(f"Erreur conversion (code {ret}) pour valeur {num_value}")
    return result.value


# ---------------------------------------------------------------------
# ⚙️ DÉCODAGE DES POINTS PEIS – PROCESS 0 (t, Ewe, I)
# ---------------------------------------------------------------------
def decode_peis_process0(point, board_type, eclib, timebase, start_time_ms):
    """
    Process 0 PEIS (VMP-300):
        0 : t_high
        1 : t_low
        2 : Ewe
        3 : I
    """
    try:
        t_high = _to_uint32(point[0])
        t_low  = _to_uint32(point[1])

        # Timebase : 24 µs par défaut pour PEIS process 0
        if timebase is None or timebase <= 0:
            timebase = 24e-6

        raw_count = (t_high << 32) | t_low
        t = raw_count * timebase + (start_time_ms * 0.001)

        ewe = convert_numeric(point[2], board_type, eclib)
        cur = convert_numeric(point[3], board_type, eclib)

        return t, ewe, cur

    except Exception as e:
        print(f"⚠️ Erreur décodage PEIS (Process 0) : {e}")
        return 0.0, 0.0, 0.0


# ---------------------------------------------------------------------
# ⚙️ DÉCODAGE DES POINTS PEIS – PROCESS 1 (impédance)
# ---------------------------------------------------------------------
def decode_peis_point(point, board_type, eclib):
    """
    PEIS Process 1 – VMP-300 / SP-200 (1er ensemble WE) :

        0 : freq
        1 : |Ewe|
        2 : |I|
        3 : Phase(Zwe)      (deg)
        4 : Ewe (DC)
        5 : I   (DC)
        6 : réservé
        7 : |Ece|
        8 : |Ice|
        9 : Phase(Zce)
        10: Ece
        13: t (selon firmware)

    Remarque : |Z| n'est PAS stocké, on le calcule :
        |Z| = |Ewe| / |I|
    """
    try:
        n = len(point)
        if n < 4:
            # on renvoie aussi t_eis (dernier champ) → 8 valeurs
            return 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

        freq    = convert_numeric(point[0], board_type, eclib) if n > 0 else 0.0
        ewe_abs = convert_numeric(point[1], board_type, eclib) if n > 1 else 0.0
        i_abs   = convert_numeric(point[2], board_type, eclib) if n > 2 else 0.0
        phase   = convert_numeric(point[3], board_type, eclib) if n > 3 else 0.0  # deg

        ewe_dc = convert_numeric(point[4], board_type, eclib) if n > 4 else 0.0
        iwe_dc = convert_numeric(point[5], board_type, eclib) if n > 5 else 0.0

        # temps du point d’EIS (si présent dans le buffer)
        t_eis = convert_numeric(point[13], board_type, eclib) if n > 13 else 0.0

        # |Z| = |Ewe| / |I|
        if i_abs != 0:
            zwe_mod = abs(ewe_abs / i_abs)
        else:
            zwe_mod = 0.0

        phase_rad = radians(phase)
        zre = zwe_mod * cos(phase_rad)
        zim = zwe_mod * sin(phase_rad)
        zmod = sqrt(zre**2 + zim**2)
        phase_deg = degrees(atan2(zim, zre))

        # on renvoie aussi t_eis (8ème valeur)
        return freq, zmod, zre, zim, phase_deg, ewe_dc, iwe_dc, t_eis

    except Exception as e:
        print(f"⚠️ Erreur de décodage PEIS (Process 1) : {e}")
        return 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0


# ---------------------------------------------------------------------
# 🚀 FONCTION PRINCIPALE : RUN_PEIS
# ---------------------------------------------------------------------
def run_peis(peis_params, on_log=None, on_point=None, stop_flag=None):
    """
    Lance une expérience PEIS complète.

    peis_params : dict contenant au minimum les clés suivantes :
        - binary_path
        - address
        - channel
        - tech_file
        - firmware_path
        - fpga_path

        - vs_initial
        - Initial_Voltage_step
        - Duration_step
        - Record_every_dT
        - Record_every_dI
        - Initial_frequency
        - Final_frequency
        - Frequency_number
        - sweep
        - Amplitude_Voltage
        - Average_N_times
        - Correction
        - Wait_for_steady

    on_log(msg: str)  : callback pour afficher des messages (GUI)
    on_point(freq, zre, zim, t_eis) : callback pour les points EIS (GUI)
    stop_flag() -> bool : si True, la fonction s’arrête proprement.
    """

    def log(msg):
        if on_log is not None:
            on_log(msg)
        else:
            print(msg)

    # Récupération des paramètres avec valeurs par défaut
    binary_path    = peis_params.get("binary_path", r"C:\EC-Lab Development Package\lib")
    address        = peis_params.get("address", "USB0")
    channel        = int(peis_params.get("channel", 1))
    tech_file      = peis_params.get("tech_file", "peis4.ecc")
    firmware_path  = peis_params.get("firmware_path", "kernel4.bin")
    fpga_path      = peis_params.get("fpga_path", "vmp_iv_0395_aa.xlx")

    vs_initial_val          = bool(peis_params.get("vs_initial", True))
    initV_val               = float(peis_params.get("Initial_Voltage_step", 0.0))
    duration_step_val       = float(peis_params.get("Duration_step", 0.0))
    rec_dT_val              = float(peis_params.get("Record_every_dT", 0.0))
    rec_dI_val              = float(peis_params.get("Record_every_dI", 0.0))
    f_start_val             = float(peis_params.get("Initial_frequency", 1e6))
    f_stop_val              = float(peis_params.get("Final_frequency", 0.1))
    sweep_val               = bool(peis_params.get("sweep", False))
    n_freq_val              = int(peis_params.get("Frequency_number", 35))
    ampV_val                = float(peis_params.get("Amplitude_Voltage", 0.5))
    n_avg_val               = int(peis_params.get("Average_N_times", 5))
    corr_val                = bool(peis_params.get("Correction", False))
    wait_steady_val         = float(peis_params.get("Wait_for_steady", 0.1))

    try:
        DLL = "EClib64.dll" if c_is_64b else "EClib.dll"

        api = KBIO_api(os.path.join(binary_path, DLL))
        id_, info = api.Connect(address)
        log(f"✅ Connecté : {info}")

        board_type = api.GetChannelBoardType(id_, channel)
        eclib = init_converter(binary_path)

        log("➡️ Chargement du firmware ...")
        api.LoadFirmware(
            id_,
            api.channel_map({channel}),
            firmware=firmware_path,
            fpga=fpga_path,
            force=True
        )
        log("✅ Firmware chargé avec succès.\n")

        # -----------------------------------------------------------------
        # ⚙️ PARAMÈTRES COMPLETS PEIS
        # -----------------------------------------------------------------
        # Tous les noms doivent correspondre EXACTEMENT à ceux du .ecc (doc EC-Lab)

        # DC / Step
        vs_init        = ECC_parm("vs_initial", bool)
        initV          = ECC_parm("Initial_Voltage_step", float)
        duration_step  = ECC_parm("Duration_step", float)

        # Enregistrement continu
        rec_dT         = ECC_parm("Record_every_dT", float)
        rec_dI         = ECC_parm("Record_every_dI", float)

        # Fréquences
        f_start        = ECC_parm("Initial_frequency", float)
        f_stop         = ECC_parm("Final_frequency", float)
        sweep          = ECC_parm("sweep", bool)
        n_freq         = ECC_parm("Frequency_number", int)

        # Amplitude AC
        ampV           = ECC_parm("Amplitude_Voltage", float)

        # Moyenne / correction
        n_avg          = ECC_parm("Average_N_times", int)
        corr           = ECC_parm("Correction", bool)
        wait_steady    = ECC_parm("Wait_for_steady", float)

        params = [
            # DC / step
            make_ecc_parm(api, vs_init, vs_initial_val),
            make_ecc_parm(api, initV, initV_val),
            make_ecc_parm(api, duration_step, duration_step_val),

            # Enregistrement continu
            make_ecc_parm(api, rec_dT, rec_dT_val),
            make_ecc_parm(api, rec_dI, rec_dI_val),

            # Fréquences
            make_ecc_parm(api, f_start, f_start_val),
            make_ecc_parm(api, f_stop,  f_stop_val),
            make_ecc_parm(api, sweep, sweep_val),
            make_ecc_parm(api, n_freq, n_freq_val),

            # Amplitude
            make_ecc_parm(api, ampV, ampV_val),

            # Moyenne / correction
            make_ecc_parm(api, n_avg, n_avg_val),
            make_ecc_parm(api, corr, corr_val),
            make_ecc_parm(api, wait_steady, wait_steady_val),
        ]

        ecc = make_ecc_parms(api, *params)

        log("➡️ Chargement de la technique PEIS ...")
        api.LoadTechnique(id_, channel, tech_file, ecc, first=True, last=True)
        log("✅ Technique PEIS chargée.\n")

        api.StartChannel(id_, channel)
        log("▶️ Expérience PEIS démarrée ...")

        # -----------------------------------------------------------------
        # 📁 Sauvegarde CSV
        # -----------------------------------------------------------------
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_imp_filename = f"peis_imp_{timestamp}.csv"   # Process 1 (EIS)
        csv_dc_filename  = f"peis_dc_{timestamp}.csv"    # Process 0 (Ewe/I vs t)

        freq_list, zre_list, zim_list = [], [], []

        with open(csv_imp_filename, "w", encoding="utf-8") as csv_imp, \
             open(csv_dc_filename,  "w", encoding="utf-8") as csv_dc:

            csv_imp.write(
                "freq (Hz),Zmod (Ohm),Zreal (Ohm),Zimag (Ohm),"
                "Phase (deg),Ewe_DC (V),I_DC (A)\n"
            )
            csv_dc.write("time (s),Ewe (V),I (A)\n")

            log("📡 Lecture des données en cours ...")

            while True:
                if stop_flag is not None and stop_flag():
                    log("⏹ Arrêt demandé par l'utilisateur.")
                    api.StopChannel(id_, api.channel_map({channel}))
                    break

                data = api.GetData(id_, channel)
                status, tech_name = get_info_data(api, data)

                timebase      = getattr(data, "TimeBase", 24e-6)
                start_time_ms = getattr(data, "StartTime", 0.0)

                for point in get_experiment_data(api, data, tech_name, board_type):

                    # Process 0 : 4 valeurs → t_high, t_low, Ewe, I
                    if len(point) == 4:
                        t, ewe0, i0 = decode_peis_process0(
                            point,
                            board_type,
                            eclib,
                            timebase,
                            start_time_ms
                        )
                        if t > 0:
                            log(
                                f"[P0] t = {t:9.3f} s | "
                                f"Ewe = {ewe0:8.5f} V | "
                                f"I = {i0:9.4e} A"
                            )
                            csv_dc.write(f"{t},{ewe0},{i0}\n")
                            csv_dc.flush()

                    # Process 1 : ≥ 7 valeurs → point d’impédance complet
                    elif len(point) >= 7:
                        freq, zmod, zre, zim, phase, ewe_dc, iwe_dc, t_eis = decode_peis_point(
                            point,
                            board_type,
                            eclib
                        )
                        if freq > 0:
                            log(
                                f"[P1] f = {freq:9.2f} Hz | "
                                f"Z = {zmod:9.3e} Ω ({zre:9.3e} + j {zim:9.3e}) | "
                                f"φ = {phase:7.2f}° | "
                                f"Ewe_DC = {ewe_dc:8.5f} V | "
                                f"I_DC = {iwe_dc:9.4e} A | "
                                f"T = {t_eis:9.3f} s"
                            )
                            csv_imp.write(
                                f"{freq},{zmod},{zre},{zim},{phase},{ewe_dc},{iwe_dc}\n"
                            )
                            csv_imp.flush()
                            freq_list.append(freq)
                            zre_list.append(zre)
                            zim_list.append(zim)

                            if on_point is not None:
                                # callback pour la GUI
                                on_point(freq, zre, zim, t_eis)

                    else:
                        # format inattendu (autre process, etc.)
                        pass

                if status == "STOP":
                    log("\n⚠️ Fin de la mesure (status STOP).")
                    break

                time.sleep(0.1)

        api.Disconnect(id_)
        log(f"🔌 Instrument déconnecté.")
        log(f"💾 Données EIS        : {csv_imp_filename}")
        log(f"💾 Données Ewe/I vs t : {csv_dc_filename}")
        log("✅ Expérience PEIS terminée avec succès.\n")

    except KeyboardInterrupt:
        log("\n⛔ Exécution interrompue manuellement.")
    except Exception as e:
        log(f"❌ Erreur rencontrée : {exception_brief(e, True)}")


# Permet d'exécuter en mode "console" pour tester sans GUI
if __name__ == "__main__":
    default_params = {
        "binary_path": r"C:\EC-Lab Development Package\lib",
        "address": "USB0",
        "channel": 1,
        "tech_file": "peis4.ecc",
        "firmware_path": "kernel4.bin",
        "fpga_path": "vmp_iv_0395_aa.xlx",

        "vs_initial": True,
        "Initial_Voltage_step": 0.0,
        "Duration_step": 0.0,
        "Record_every_dT": 0.0,
        "Record_every_dI": 0.0,
        "Initial_frequency": 1e6,
        "Final_frequency": 0.1,
        "Frequency_number": 35,
        "sweep": False,
        "Amplitude_Voltage": 0.5,
        "Average_N_times": 5,
        "Correction": False,
        "Wait_for_steady": 0.1,
    }

    run_peis(default_params)
