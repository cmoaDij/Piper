"""Bind commissioned Piper and D435 transports to the shared station workflow."""

from box_skills import BoxStation
from piper_v4_drive import PiperV4Drive
from station_skills import StationController
from station_vision import StationVision
from v4_skills import VialStation


def prepare_station(piper_io, calibration, camera_and_rack, job, grip, insertion, acceptance, *,
                    box_drive=None, box_vision=None, hinges=None, box_moves=None, box_sample_max_age_s=None,
                    frame_sink=None, event=None, grip_residual=None, grip_event=None):
    """Build the ready-to-run local controller using operator-supplied calibration and transports."""
    vision = StationVision(camera_and_rack, calibration.rack_plane_z_m)
    drive = PiperV4Drive(piper_io, calibration, vision, job.source_slot)
    vials = VialStation(drive, vision, job, grip, insertion, tip_in_flange=calibration.flange_to_vial_m,
                        vial_radius_m=calibration.vial_radius_m, evidence=frame_sink, box_vision=box_vision)
    if job.transfer_only:
        station = vials
    else:
        if any(item is None for item in (box_drive, box_vision, hinges, box_moves)) or not job.new_box_load:
            raise ValueError("A complete job requires calibrated box views, motion, and the replacement load manifest.")
        max_age = calibration.sample_max_age_s if box_sample_max_age_s is None else box_sample_max_age_s
        station = BoxStation(vials, box_drive, box_vision, job, acceptance, hinges, box_moves,
                             motion_sample_max_age_s=max_age, grip_residual=grip_residual, grip_event=grip_event)
    return StationController(station, job, acceptance, event=event)
