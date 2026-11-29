import logging
import time
import numpy as np
from scipy.stats import norm

from src.simulation.Offers import TravellerOffer
from src.fleetctrl.FleetControlBase import FleetControlBase
from src.fleetctrl.PoolingIRSOnly import PoolingInsertionHeuristicOnly

from src.fleetctrl.planning.PlanRequest import PlanRequest
from src.fleetctrl.pooling.objectives import return_pooling_objective_function
from src.fleetctrl.pooling.immediate.insertion import insertion_with_heuristics
from src.misc.globals import *
LOG = logging.getLogger(__name__)
LARGE_INT = 100000

INPUT_PARAMETERS_PoolingInsertionHeuristicOnlyOfferAdjustment = {
    "doc" : "this class represents a ride-pooling MoD-operator. the operators uses an insertion heuristic for assignment",
    "inherit" : "FleetControlBase",
    "input_parameters_mandatory": [],
    "input_parameters_optional": [],
    "mandatory_modules": [],
    "optional_modules": []
}

class PoolingInsertionHeuristicOnlyOfferAdjustment(PoolingInsertionHeuristicOnly):
    """This class extends the PoolingInsertionHeuristicOnly class to include offer adjustment functionality.

    IMPORTANT NOTE:
    Both the new and the previously assigned plan are stored and await an instant response of the request. Therefore,
    this fleet control module is only consistent for the ImmediateOfferSimulation class.
    """
    def __init__(self, op_id, operator_attributes, list_vehicles, routing_engine, zone_system, scenario_parameters,
                 dir_names, op_charge_depot_infra=None, list_pub_charging_infra= []):
        """The specific attributes for the fleet control module are initialized. Strategy specific attributes are
        introduced in the children classes.

        :param op_id: operator id
        :type op_id: int
        :param operator_attributes: dictionary with keys from globals and respective values
        :type operator_attributes: dict
        :param list_vehicles: simulation vehicles; their assigned plans should be instances of the VehicleRouteLeg class
        :type list_vehicles: list
        :param routing_engine: routing engine
        :type routing_engine: Network
        :param scenario_parameters: access to all scenario parameters (if necessary)
        :type scenario_parameters: dict
        :param dirnames: directories for output and input
        :type dirnames: dict
        :param op_charge_depot_infra: reference to a OperatorChargingAndDepotInfrastructure class (optional) (unique for each operator)
        :type OperatorChargingAndDepotInfrastructure: OperatorChargingAndDepotInfrastructure
        :param list_pub_charging_infra: list of PublicChargingInfrastructureOperator classes (optional) (accesible for all agents)
        :type list_pub_charging_infra: list of PublicChargingInfrastructureOperator
        """
        super().__init__(op_id, operator_attributes, list_vehicles, routing_engine, zone_system, scenario_parameters,
                         dir_names=dir_names, op_charge_depot_infra=op_charge_depot_infra, list_pub_charging_infra=list_pub_charging_infra)

        
        # TODO # make standard in FleetControlBase

        ## New attributes for offer adjustment:
        self.reliable_tt_det = scenario_parameters.get('reliable_tt_det', 0)
        self.f_det = scenario_parameters.get('f_det', None)
        self.reliable_tt_prob = scenario_parameters.get('reliable_tt_prob', None)
        self.k_quantile = scenario_parameters.get('k_quantile',None)
        self.vid_vehicle_obj_dict = {veh.vid: veh for veh in self.sim_vehicles}
        self.scenario_parameters = scenario_parameters

    def user_request(self, rq, sim_time):
        """This method is triggered for a new incoming request. It generally adds the rq to the database. It has to
        return an offer to the user. This operator class only works with immediate responses and therefore either
        sends an offer or a rejection.

        :param rq: request object containing all request information
        :type rq: RequestDesign
        :param sim_time: current simulation time
        :type sim_time: float
        :return: offer
        :rtype: TravellerOffer
        """
        t0 = time.perf_counter()
        LOG.debug(f"Incoming request {rq.__dict__} at time {sim_time}")
        self.sim_time = sim_time
        prq = PlanRequest(rq, self.routing_engine, min_wait_time=self.min_wait_time,
                          max_wait_time=self.max_wait_time,
                          max_detour_time_factor=self.max_dtf, max_constant_detour_time=self.max_cdt,
                          add_constant_detour_time=self.add_cdt, min_detour_time_window=self.min_dtw,
                          boarding_time=self.const_bt)

        rid_struct = rq.get_rid_struct()
        self.rq_dict[rid_struct] = prq

        if prq.o_pos == prq.d_pos:
            LOG.debug(f"automatic decline for rid {rid_struct}!")
            self._create_rejection(prq, sim_time)
            return

        o_pos, t_pu_earliest, t_pu_latest = prq.get_o_stop_info()
        if t_pu_earliest - sim_time > self.opt_horizon:
            self.reservation_module.add_reservation_request(prq, sim_time)
            offer = self.reservation_module.return_immediate_reservation_offer(prq.get_rid_struct(), sim_time)
            LOG.debug(f"reservation offer for rid {rid_struct} : {offer}")
        else:
            list_tuples = insertion_with_heuristics(sim_time, prq, self, force_feasible_assignment=True)

            if len(list_tuples) > 0:
                (vid, vehplan, delta_cfv) = min(list_tuples, key=lambda x:x[2])
                self.tmp_assignment[rid_struct] = vehplan
                offer = self._create_user_offer(prq, sim_time, vehplan)
                LOG.debug(f"new offer for rid {rid_struct} : {offer}")
            else:
                LOG.debug(f"rejection for rid {rid_struct}")
                self._create_rejection(prq, sim_time)
     
        if self.repo and not prq.get_reservation_flag():
            self.repo.register_user_request(prq, sim_time)
                            
        # record cpu time
        dt = round(time.perf_counter() - t0, 5)
        old_dt = self._get_current_dynamic_fleetcontrol_value(sim_time, G_FCTRL_CT_RQU)
        if old_dt is None:
            new_dt = dt
        else:
            new_dt = old_dt + dt
        output_dict = {G_FCTRL_CT_RQU: new_dt}
        self._add_to_dynamic_fleetcontrol_output(sim_time, output_dict)

    def get_user_trip_segments(self, plan_stop_list, prq, assigned_veh_pos):
        """
        Splits the assigned PlanStops of a vehicle into the user trip segments:
        - waiting_segment: from first element up to (and including) o --> Current Vehicle Position to Pick-Up
        - driving_segment: from o up to (and including) d --> Pick-Up to Drop-Off
        """

        #print(f"plan_stop_list: {plan_stop_list}")
        prq_o_index = 0
        prq_o_pos = None
        prq_d_index = 0
        prq_d_pos = None
        for index, ps in enumerate(plan_stop_list):
            if 1 in ps.boarding_dict: # check if any boarding is planned at this stop
                if prq.get_rid_struct() in ps.boarding_dict[1]:
                    #print(f"Found boarding stop for request {prq.get_rid_struct()} at index {index} with pos {ps.pos}")
                    prq_o_index = index
                    prq_o_pos = ps.pos
    
            if -1 in ps.boarding_dict: # check if any alighting is planned at this stop
                if prq.get_rid_struct() in ps.boarding_dict[-1]: 
                    #print(f"Found alighting stop for request {prq.get_rid_struct()} at index {index} with pos {ps.pos}")
                    prq_d_index = index
                    prq_d_pos = ps.pos
  
        plan_stop_positions = [ps.pos for ps in plan_stop_list]
        if prq.o_pos not in plan_stop_positions or prq.d_pos not in plan_stop_positions:
            raise ValueError("o and d must both be in the input list")


        if prq_d_index < prq_o_index:
            print(f"plan_stop_positions: {plan_stop_positions}")
            print(f"o: {prq_o_pos}, d: {prq_d_pos}")
            raise ValueError("d must come after o in the list")
        if assigned_veh_pos != plan_stop_positions[0]:
            waiting_segment = [assigned_veh_pos] + plan_stop_positions[:prq_o_index + 1] 
        elif assigned_veh_pos == prq_o_pos:
            waiting_segment = []
        else:
            waiting_segment = plan_stop_positions[:prq_o_index + 1]
        driving_segment = plan_stop_positions[prq_o_index:prq_d_index + 1]

        return waiting_segment, driving_segment

    def normal_percentile(self,mean, variance, p):
        return mean + np.sqrt(variance) * norm.ppf(p)


    def lognormal_percentile(self,mean, variance, p):
        sigma_ln_sq = np.log1p(variance / mean**2)
        mu_ln = np.log(mean) - 0.5 * sigma_ln_sq

        return np.exp(mu_ln + np.sqrt(sigma_ln_sq) * norm.ppf(p))

    

    def get_user_trip_segment_tt_variance(self, user_trip_segment_nodes):
        ##
        print(f"user_trip_segment_nodes: {user_trip_segment_nodes}")
        breakpoint()
        if len(user_trip_segment_nodes) == 1:
            raise ValueError("User trip segment must contain at least 2 nodes")
        elif len(user_trip_segment_nodes) == 0:
            return 0, 0
        user_trip_segment_path_nodes = []
        ## Iterating over legs
        segment_tt_list = []
        segment_var_list = []

        ## A segment may consist of multiple legs, each leg is defined by two consecutive nodes in the user_trip_segment_nodes list. 
        ## For each leg, we will find the best route and calculate the travel time and variance for that leg.
        
        ## Iterate over legs:
        for i in range(len(user_trip_segment_nodes) - 1):
            
            all_nodes_in_leg = self.routing_engine.return_best_route_1to1(user_trip_segment_nodes[i], user_trip_segment_nodes[i + 1])
            print(f"leg_nodes: {all_nodes_in_leg}")
            leg_tt_list = []
            leg_var_list = []
            for i in range(len(all_nodes_in_leg) - 1):
                edge = (all_nodes_in_leg[i], all_nodes_in_leg[i + 1])
                edge_tt = self.routing_engine.return_travel_costs_1to1((edge[0],None,None), (edge[1],None,None))
                edge_var = float(self.routing_engine.edge_var_dict.get(edge, 0))
                leg_tt_list.append(edge_tt[0])
                leg_var_list.append(edge_var)
            segment_tt_list.extend(leg_tt_list)
            segment_var_list.extend(leg_var_list)
    

           
        return segment_tt_list, segment_var_list

    def get_segment_offer_tt(self, prq, tt_list, var_list):
        if (self.reliable_tt_prob in [1, "CLT_n","CLT_ln","FW", "RK_n","RK_ln"] and self.reliable_tt_det == 1):
            raise ValueError("reliable_tt_prob and reliable_tt_det cannot be used together. Please choose one method for travel time estimation.")
        elif self.reliable_tt_det == 1:
           tt = sum(tt_list)
           offer_tt = float(self.f_det)*tt
        elif self.reliable_tt_prob is not None:
           
            if self.reliable_tt_prob == "CLT_n":
                #Central Limit Theorem method for travel time estimation
                tt = sum(tt_list)
                var = sum(var_list)
                offer_tt = self.normal_percentile(tt, var, float(self.k_quantile))
            elif self.reliable_tt_prob == "CLT_ln":
                #Central Limit Theorem method for travel time estimation
                tt = sum(tt_list)
                var = sum(var_list)
                offer_tt = self.lognormal_percentile(tt, var, float(self.k_quantile))
            elif self.reliable_tt_prob == "FW":
                raise NotImplementedError("Fenton-Wilkinson method for travel time estimation is not yet implemented.")
                # TODO: Implement the Fenton-Wilkinson method for travel time estimation
            elif self.reliable_tt_prob == "RK_n ":
                # Rahka-Kaparisas method for travel time estimation
                tt = sum(tt_list)
                n = len(tt_list)
                rel_error = np.sqrt(var_list) / np.asarray(tt_list)
                var = (tt / n)**2 * np.sum(rel_error)**2
                offer_tt = self.normal_percentile(tt, var, float(self.k_quantile))
            
            elif self.reliable_tt_prob == "RK_ln":
                # Rahka-Kaparisas method for travel time estimation
                tt = sum(tt_list)
                n = len(tt_list)
                rel_error = np.sqrt(var_list) / np.asarray(tt_list)
                var = (tt / n)**2 * np.sum(rel_error)**2
                offer_tt = self.lognormal_percentile(tt, var, float(self.k_quantile))
            else:
                raise ValueError("Invalid value for reliable_tt_prob. Must be None, 'CLT', 'FW', or 'RK'.")
        else:
           offer_tt = float(tt)
        return offer_tt

    def _create_user_offer(self, prq, simulation_time, assigned_vehicle_plan=None, offer_dict_without_plan={}):
        """ creating the offer for a requests

        :param prq: plan request
        :type prq: PlanRequest obj
        :param simulation_time: current simulation time
        :type simulation_time: int
        :param assigned_vehicle_plan: vehicle plan of initial solution to serve this request
        :type assigned_vehicle_plan: VehiclePlan None
        :param offer_dict_without_plan: can be used to create an offer that is not derived from a vehicle plan
                    entries will be used to create/extend offer
        :type offer_dict_without_plan: dict or None
        :return: offer for request
        :rtype: TravellerOffer
        """
        if assigned_vehicle_plan is not None:       
            assigned_veh_obj = self.vid_vehicle_obj_dict.get(assigned_vehicle_plan.vid)
            # A segment is defined as a list of nodes that are traversed in order. The first node is the starting point and the last node is the destination. 
            # The nodes in between are intermediate stops. The waiting segment includes the current vehicle position and all stops up to and including the pick-up stop. The driving segment includes all stops from the pick-up stop up to and including the drop-off stop.
            waiting_segment, driving_segment = self.get_user_trip_segments(assigned_vehicle_plan.list_plan_stops, prq, assigned_veh_obj.pos)
            print(f"Request {prq.get_rid_struct()} Waiting Segment: {waiting_segment}, Driving Segment: {driving_segment}")
            breakpoint()
            waiting_tt_list, waiting_var_list =  self.get_user_trip_segment_tt_variance(waiting_segment)
            driving_tt_list, driving_var_list =  self.get_user_trip_segment_tt_variance(driving_segment)            

            waiting_offer_tt = self.get_segment_offer_tt(prq,waiting_tt_list, waiting_var_list)
            driving_offer_tt = self.get_segment_offer_tt(prq,driving_tt_list, driving_var_list)
            #print(f"Request {prq.get_rid_struct()} Transport Times - Waiting Segment: {waiting_offer_tt}, Driving Segment: {driving_offer_tt}")
            
            ## Add Boarding Times for in between stops in waiting and driving segments
            waiting_offer_tt += max(0,float(self.scenario_parameters.get("op_const_boarding_time", 0))*(len(waiting_segment)-2)) # adding boarding times --> Pick-Up/Drop-Off Times from other requests 
            driving_offer_tt += max(0,float(self.scenario_parameters.get("op_const_boarding_time", 0))*(len(driving_segment)-1)) # adding boarding times --> Pick-Up Time for Request included in driving time, drop-off time excluded
            
            ## Add Boarding Time before waiting segement can start
            if assigned_vehicle_plan.list_plan_stops[0].started_at is not None:
                remaining_boarding_time = float(self.scenario_parameters.get("op_const_boarding_time", 0)) - (simulation_time - assigned_vehicle_plan.list_plan_stops[0].started_at)
                waiting_offer_tt += remaining_boarding_time
            
            ## If waiting time is zero and boarding already started at sane node
            elif waiting_offer_tt == 0 and assigned_vehicle_plan.list_plan_stops[0].started_at is not None:
                remaining_boarding_time = float(self.scenario_parameters.get("op_const_boarding_time", 0)) - (simulation_time - assigned_vehicle_plan.list_plan_stops[0].started_at)
                driving_offer_tt += remaining_boarding_time
            
            # offer = {G_OFFER_WAIT: pu_time - simulation_time, G_OFFER_DRIVE: do_time - pu_time,
            #          G_OFFER_FARE: int(prq.init_direct_td * self.dist_fare + self.base_fare)}
            pu_time, do_time = assigned_vehicle_plan.pax_info.get(prq.get_rid_struct())
           
            offer = TravellerOffer(prq.get_rid_struct(), self.op_id, waiting_offer_tt,driving_offer_tt,
                                   self._compute_fare(simulation_time, prq, assigned_vehicle_plan))
            prq.set_service_offered(offer)  # has to be called
        else:
            offer = self._create_rejection(prq, simulation_time)
        return offer

    def assign_vehicle_plan(self, veh_obj, vehicle_plan, sim_time, force_assign=False, assigned_charging_task=None, add_arg=None):
        super().assign_vehicle_plan(veh_obj, vehicle_plan, sim_time, force_assign=force_assign, assigned_charging_task=assigned_charging_task, add_arg=add_arg)

    def lock_current_vehicle_plan(self, vid):
        super().lock_current_vehicle_plan(vid)

    def _lock_vid_rid_pickup(self, sim_time, vid, rid):
        super()._lock_vid_rid_pickup(sim_time, vid, rid)

