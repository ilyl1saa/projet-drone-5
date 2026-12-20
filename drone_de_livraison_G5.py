# -*- coding: utf-8 -*-
# Drone de livraison de petits colis légers/Projet drone par le groupe 5 (ULC-ICAM)
# Saisit 1 à 3 adresses, décolle, livre chaque colis, revient et atterrit, en surveillant la batterie et la charge
# Simulation : SITL lancé dans Mission Planner. SOFTWARE IN THE LOOP
# Modules : pip install dronekit geopy pymavlink future

import collections, collections.abc #participe à la correction de compatibilité puis accède à la classe compatible avec 3.10
collections.MutableMapping = collections.abc.MutableMapping 

import math, time #Calculs mathématiques et trigonométriques,Temporisations délais et durées
from datetime import datetime #permet de récupérer la date et l'heure réelle d'une opération
from dronekit import connect, VehicleMode, LocationGlobalRelative #etablit la communication avec le drone,modifie son mode de fonctionnement,definit une position GPS
from geopy.geocoders import Nominatim #transforme une adresse écrite en coordonnées géographiques

# --- Paramètres ---
CONNEXION = "tcp:127.0.0.1:5763"   # port libre de Mission Planner,adresse de communication avec le drone
MAX_ADRESSES = 3 #max de destinations par mission
ALTITUDE_MAX = 120                 # altitude maximale
RAYON_ARRIVEE = 3                  # tolérance horizontale d'arrivée
RESERVE = 20                      # reserve énergetique
JOURNAL = "journal_livraisons.txt" # nom du fichier contenant l'historique des livraisons 

# Paramètres physiques et énergétiques -
SIMULATION = True                  # Utilise le modèle d'autonomie du simulateur
AUTONOMIE_SITL = 8 * 60            #Autonomie de référence du simulateur
MASSE_DRONE = 1500                # Masse à vide retenue en ESE
MASSE_MECANISME = 50               # Masse supposé du mecanisme de livraison 
CHARGE_MAX = 500                   # charge supplémentaire maximale
ENERGIE_BATTERIE = 74 #énergie nominale de la batterie
PUISSANCE_PROP_REF = 194 #puissance de propulsion à vide
PUISSANCE_ELEC = 10 # puissance consommé de l'électronique
MARGE_TEMPS = 0.75 #coefficient de prudence énergétique

geolocator = Nominatim(user_agent="ulc-icam-groupe5-drone-livraison")
t0, b0 = None, None                # heure et batterie au décollage


def distance(lat1, lon1, lat2, lon2):
    """Distance en mètres entre deux points GPS (formule de Haversine)."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    a = (math.sin((p2 - p1) / 2) ** 2
         + math.cos(p1) * math.cos(p2) * math.sin(math.radians(lon2 - lon1) / 2) ** 2)
    return 6371000 * 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))


def puissance(charge):
    """Puissance théorique (W) en stationnaire, charge supplémentaire en g."""
    return PUISSANCE_PROP_REF * ((MASSE_DRONE + charge) / MASSE_DRONE) ** 1.5 + PUISSANCE_ELEC


def autonomie(charge):
    """Durée à partir de 100 % jusqu'à la réserve, en secondes."""
    fraction = (100 - RESERVE) / 100
    if SIMULATION:
        return AUTONOMIE_SITL * fraction * (MASSE_DRONE / (MASSE_DRONE + charge)) ** 1.5
    return ENERGIE_BATTERIE * fraction * 3600 / puissance(charge)

def taux_batterie(charge):
    """Consommation estimée en points de batterie par seconde."""
    return (100 - RESERVE) / autonomie(charge)


def niveau_batterie(vehicle):
    niveau = vehicle.battery.level
    return niveau if niveau is not None and 0 <= niveau <= 100 else None


def journaliser(texte):
    with open(JOURNAL, "a", encoding="utf-8") as f:
        f.write(datetime.now().strftime("%Y-%m-%d %H:%M:%S  ") + texte + "\n")


def batterie_pour(vehicle, metres, altitude, vitesse, charge, attente=0): #Sécurité énergétique pendant le vol
    """Niveau minimal estimé pour parcourir la distance et atterrir."""
    taux = taux_batterie(charge)
    niveau = niveau_batterie(vehicle)
    if t0 is not None and b0 is not None and niveau is not None:
        ecoule = time.time() - t0
        if ecoule >= 20:
            taux = max(taux, (b0 - niveau) / ecoule)
    duree = metres / vitesse + altitude + 10 + attente
    return RESERVE + duree * taux / MARGE_TEMPS


def demander_nombre(question, mini, maxi): #contrôle des valeurs saisies par l'utilisateur 
    while True:
        try:
            v = float(input(question).replace(",", "."))
            if mini <= v <= maxi:
                return v
        except ValueError:
            pass
        print("  Entrez un nombre entre {} et {}.".format(mini, maxi))


def saisir_adresses():
    """1 à 3 adresses, avec contrôle immédiat de la charge restante."""
    points = []
    while len(points) < MAX_ADRESSES:
        reste = CHARGE_MAX - MASSE_MECANISME - sum(p[3] for p in points)
        if reste < 1:
            print("Charge disponible épuisée. Fin de la saisie.")
            break
        print(f"Masse encore disponible : {reste:.2f} g")
        nom = input(f"Adresse {len(points) + 1} (Entrée pour terminer) : ").strip()
        if not nom:
            if points:
                break
            continue
        try:
            lieu = geolocator.geocode(nom, country_codes="cd", timeout=10)
        except Exception as e:
            lieu = None
            print("  Erreur réseau :", e)
        time.sleep(1)
        if lieu is None:
            print("  Introuvable, réessayez.")
            continue
        print("  ->", lieu.address)
        masse = demander_nombre(f"  Masse du colis, emballage compris (max {reste:.2f} g) : ", 1, reste)
        points.append((nom, lieu.latitude, lieu.longitude, masse))
    return points
    

def plan_valide(vehicle, depart, points, altitude, vitesse): #prevenir un problème énergétique avant le décollage
    """Renvoie le niveau minimal requis après confirmation, ou False."""
    charge = MASSE_MECANISME + sum(p[3] for p in points)
    if not points or len(points) > MAX_ADRESSES or charge > CHARGE_MAX + 1e-9:
        print("Nombre d'adresses ou charge non autorisés.")
        return False
    niveau = niveau_batterie(vehicle)
    if niveau is None : 
        print("Niveau de batterie inconnu.")
        return False

    print(f"Charge initiale : {charge:.1f} g (max {CHARGE_MAX} g)")
    position, total = depart, 0
    duree = altitude                    # montée estimée à 1 m/s
    energie = puissance(charge) * duree / 3600
    conso = taux_batterie(charge) * duree

    for nom, lat, lon, masse in points + [("Retour", *depart, 0)]:
        d = distance(*position, lat, lon)
        dt = d / vitesse + (3 if masse else altitude + 10)
        wh = puissance(charge) * dt / 3600
        energie += wh
        conso += taux_batterie(charge) * dt
        total += d
        duree += dt
        print(f"  -> {nom[:28]:<28} {d:6.0f} m | {charge:.1f} g | {wh:.2f} Wh (ESE)")
        charge -= masse
        position = (lat, lon)

    requis = RESERVE + conso / MARGE_TEMPS
    print(f"  Total : {total:.0f} m | {duree / 60:.2f} min")
    print(f"  Énergie ESE estimée : {energie:.2f} Wh (hors marge)")
    print(f"  Batterie ({'SITL' if SIMULATION else 'ESE'}) : {niveau} % | minimum estimé : {requis:.1f} %")
    if niveau < requis:
        print("Autonomie insuffisante.")
        return False
    if input("Décoller ? (o/n) : ").strip().lower() != "o":
        return False
    niveau = niveau_batterie(vehicle)    # revérifier après la confirmation
    return requis if niveau is not None and niveau >= requis else False


def changer_mode(vehicle, mode):
    vehicle.mode = VehicleMode(mode)
    for _ in range(20):
        if vehicle.mode.name == mode:
            return True
        time.sleep(0.5)
    print("Mode", mode, "refusé")
    return False


def decoller(vehicle, altitude, minimum_batterie):
    global t0, b0
    while not vehicle.is_armable:          # GPS et capteurs prêts ?
        print("Drone non prêt...")
        time.sleep(2)
    niveau = niveau_batterie(vehicle)
    if niveau is None or niveau < minimum_batterie:
        print("Batterie insuffisante ou inconnue avant armement.")
        return False
    if not changer_mode(vehicle, "GUIDED"):
        return False
    vehicle.armed = True
    while not vehicle.armed:
        time.sleep(1)
    t0, b0 = time.time(), vehicle.battery.level
    vehicle.simple_takeoff(altitude)
    while vehicle.location.global_relative_frame.alt < altitude * 0.95:
        if vehicle.mode.name != "GUIDED":
            return False
        time.sleep(1)
    print("Altitude atteinte")
    return True


def aller_a(vehicle, lat, lon, altitude, vitesse, depart=None, charge=CHARGE_MAX): #Interromps la mission si,les conditions deviennent défavorables
    """Vole jusqu'au point. Renvoie 'ok', 'batterie', 'mode' ou 'timeout'.
    Avec `depart`, rentre dès que la batterie suffit tout juste pour revenir."""
    ici = vehicle.location.global_relative_frame
    limite = time.time() + distance(ici.lat, ici.lon, lat, lon) / vitesse * 2 + 60
    vehicle.simple_goto(LocationGlobalRelative(lat, lon, altitude), groundspeed=vitesse)
    while True:
        if vehicle.mode.name != "GUIDED":
            return "mode"          # failsafe ou pilote
        ici = vehicle.location.global_relative_frame
        reste = distance(ici.lat, ici.lon, lat, lon)
        print("  {:6.0f} m | {:4.1f} m/s | batterie {} %".format(
            reste, vehicle.groundspeed, vehicle.battery.level))
        if depart is not None:
            retour = distance(ici.lat, ici.lon, *depart)
            niveau = niveau_batterie(vehicle)
            if niveau is None or niveau <= batterie_pour(vehicle, retour, altitude, vitesse, charge):
                return "batterie"
        if reste <= RAYON_ARRIVEE:
            return "ok"
        if time.time() > limite:
            return "timeout"
        time.sleep(1)


def retour_et_atterrissage(vehicle, depart, altitude, vitesse):
    print("\n--- RETOUR ---")
    if vehicle.mode.name != "GUIDED" or aller_a(vehicle, *depart, altitude, vitesse) != "ok":
        changer_mode(vehicle, "RTL")       # secours : l'autopilote rentre seul
    else:
        changer_mode(vehicle, "LAND")
    while vehicle.armed:                   # désarmement automatique au sol
        time.sleep(1)
    print("Drone posé")


def main():
    vehicle = connect(CONNEXION, wait_ready=True, timeout=60)
    try:
        while vehicle.gps_0.fix_type < 3:  # attendre un fix GPS 3D
            time.sleep(1)
        pos = vehicle.location.global_relative_frame
        depart = (pos.lat, pos.lon)

        altitude = demander_nombre("Altitude (m) : ", 2, ALTITUDE_MAX)
        vmax = vehicle.parameters.get("WP_SPD")   # plafond de l'autopilote

        if vmax is None or vmax < 1:
            print("Limite de vitesse indisponible.")
            return

        vitesse = demander_nombre("Vitesse (m/s) : ", 1, vmax)

        points = saisir_adresses()
        minimum_batterie = plan_valide(vehicle, depart, points, altitude, vitesse)
        if not minimum_batterie:
            return
        if not decoller(vehicle, altitude, minimum_batterie):
            if vehicle.armed:
                retour_et_atterrissage(vehicle, depart, altitude, vitesse)
            return

        charge = MASSE_MECANISME + sum(p[3] for p in points)
        for i, (nom, lat, lon, masse) in enumerate(points, 1):
            print("\n-> Livraison {} : {}".format(i, nom))
            ici = vehicle.location.global_relative_frame
            trajet = distance(ici.lat, ici.lon, lat, lon) + distance(lat, lon, *depart)
            niveau = niveau_batterie(vehicle)
            if niveau is None or niveau <= batterie_pour(vehicle, trajet, altitude, vitesse, charge, attente=3):
                journaliser("ANNULEE colis {} | {} | batterie".format(i, nom))
                break
            resultat = aller_a(vehicle, lat, lon, altitude, vitesse, depart, charge)
            if resultat != "ok":
                journaliser("ECHEC   colis {} | {} | {}".format(i, nom, resultat))
                break
            time.sleep(3)                  # largage simulé du colis
            charge -= masse                # masse restante après livraison simulée
            print("  Colis livré")
            journaliser("LIVREE  colis {} | {} | {:.0f} g | batterie {} %".format(
                i, nom, masse, vehicle.battery.level))

        retour_et_atterrissage(vehicle, depart, altitude, vitesse)
        journaliser("FIN     batterie {} %".format(vehicle.battery.level))
    except BaseException:
        if vehicle.armed:                  # Ctrl+C ou erreur : retour automatique
            vehicle.mode = VehicleMode("RTL")
        raise
    finally:
        vehicle.close()


if __name__ == "__main__":
    main()