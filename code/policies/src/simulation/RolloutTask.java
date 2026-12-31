package simulation;

import java.util.ArrayList;

import core.Route;
import core.RouteAttribute;
import core.VRPSolution;
import dataStructures.DataHandler;
import instanceGenerator.MainGenerator;
import msh.AssemblyFunction;
import msh.FutureRequests;
import parameters.GlobalParameters;

public class RolloutTask implements Runnable{

	/**
	 * Data handler for all the information of the current scenario
	 */
	private DataHandler data;
	
	/**
	 * Current elapsed time
	 */
	private double elapsed_time;
	
	/**
	 * Current scenario
	 */
	private int scenario;
	
	/**
	 * Reference to the simulator. It allows for accessing the information of the MDP
	 */
	private Simulator simulator;
	
	/**
	 * Assembler used in the last iteration
	 */
	private AssemblyFunction assembler;
	
	/**
	 * Scenarios for the potential of the simulated routes. If null, routes are chosen by total time
	 */
	private FutureRequests future_requests;
	
	/**
	 * Contains the total expected reward of accepting the task
	 */
	public double reward_accepting;
	
	/**
	 * Contains the total expected reward of rejecting the task
	 */
	public double reward_rejecting;
	
	/**
	 * Creates a new rollout task
	 * @param data
	 * @param elapsed_time
	 * @param scenario
	 * @param simulator
	 * @param assembler
	 * @param future_requests
	 */
	public RolloutTask(DataHandler data, double elapsed_time, int scenario, Simulator simulator,AssemblyFunction assembler,FutureRequests future_requests) {
		this.data=data;
		this.elapsed_time=elapsed_time;
		this.scenario=scenario;
		this.simulator=simulator;
		this.assembler=assembler;
		this.future_requests=future_requests;
	}
	
	
	@Override
	public void run() {
		try {

			// Option 1: Continue to accept the task:
			
			if(GlobalParameters.PRINT_IN_CONSOLE) {
				System.out.println("************************Roollout when accepting the task************************");	
			}
			
			// Generate a certain number of events:
			
				new MainGenerator(data,this.elapsed_time, scenario);
				
			// Create a new data handler that contains all the events that already happen and X new ones:
				
				DataHandler dataNew = new DataHandler(data.getData_file(), scenario);
				FutureRequests.Simulation simulated_future = future_requests == null ? null : future_requests.createSimulation(dataNew.nodes);
			
			// Create a rollout object:
				
				Rollout rollout = new Rollout(dataNew);
				rollout.setFutureRequests(simulated_future);
				
			// Update the rollout object using the current state of the simulation:
				
				updateRollout(rollout);
				
			// Simulate a policy over those events (usually it would be the BC policy)
				
				rollout.routing_plan = new VRPSolution();
				for(Route route : assembler.solution) {
					route = computeRouteMetricsAtEachStepNew(route);
					rollout.routing_plan.addRoute(route);
				}
				for(Integer task : assembler.accepted) {
					rollout.was_accepted[task] = 1;
					rollout.objective_function+=1;
				}
				
			// Continue to simulate:
				
				rollout.simulate_policy_reoptimize();
				
			// Store the reward obtained:
				
				reward_accepting +=  rollout.objective_function;
				rollout.close();
				if(GlobalParameters.PRINT_IN_CONSOLE) {
					System.out.println("************************Finished roollout when accepting the task************************");	
				}
				
		// Option 2: The routing plan is not modified!
				
			if(GlobalParameters.PRINT_IN_CONSOLE) {
				System.out.println("************************Roollout when rejecting the task************************");	
			}
				
			// Create a lookahead object:
				
				rollout = new Rollout(dataNew);
				rollout.setFutureRequests(simulated_future);
				
			// Update the lookahead object using the current state of the simulation:
				
				updateRollout(rollout);
				
			// Simulate a policy over those events (usually it would be the BC policy)
				
				rollout.routing_plan = new VRPSolution();
				for(Route route : assembler.initial_solution) {
					route = computeRouteMetricsAtEachStepNew(route);
					rollout.routing_plan.addRoute(route);
				}
				for(Integer task : assembler.accepted) {
					rollout.was_rejected[task] = 1;
				}
				
			
			// Continue to simulate:
				
				rollout.simulate_policy_reoptimize();
				
			// Store the reward obtained:
				
				reward_rejecting += rollout.objective_function;
				rollout.close();
				
			if(GlobalParameters.PRINT_IN_CONSOLE) {
				System.out.println("************************Finished roollout when rejecting the task************************");	
			}
		
		}
		catch(Exception e) {
			System.out.println("Problem with the multi thread lookahead");
			e.printStackTrace();
			System.exit(0);
		}
	
	}
	
	/**
	 * This method updates the rollout to ensure it mimics the current state of the simulation
	 * @param lookA
	 */
	public void updateRollout(Rollout lookA) {
		
		lookA.elapsed_time = simulator.elapsed_time;
		lookA.event_id = simulator.event_id;
		lookA.objective_function = simulator.objective_function;
		lookA.routing_plan = simulator.routing_plan;
		lookA.number_tasks_rejected = simulator.number_tasks_rejected;
		lookA.number_tasks_revealed = simulator.number_tasks_revealed;
		for(Integer id : simulator.rejected_tasks_ids) {
			lookA.rejected_tasks_ids.add(id);
		}
		for(Integer id : simulator.accepted_tasks_ids) {
			lookA.accepted_tasks_ids.add(id);
		}
		for(Integer id : simulator.new_tasks_ids) {
			lookA.new_tasks_ids.add(id);
		}
		lookA.idle_workers = simulator.idle_workers;
		for(int i=0; i<simulator.workers_destinations.length;i++) {
			lookA.workers_destinations[i] = simulator.workers_destinations[i];
			lookA.workers_arrival_times_destinations[i] = simulator.workers_arrival_times_destinations[i];
			lookA.workers_available_time_subtour[i] = simulator.workers_available_time_subtour[i];
			lookA.workers_available_walk_distance[i] = simulator.workers_available_walk_distance[i];
			lookA.workers_parking_spots[i] = simulator.workers_parking_spots[i];
			lookA.workers_returned_to_depot[i] = simulator.workers_returned_to_depot[i];
			lookA.workers_departed_from_depot[i] = simulator.workers_departed_from_depot[i];
			lookA.workers_at_the_depot[i] = simulator.workers_at_the_depot[i];
			lookA.workers_last_arrival_the_depot[i] = simulator.workers_last_arrival_the_depot[i];
		}
		
		for(int i=0; i<Math.min(lookA.was_served.length,simulator.was_served.length);i++) { //A scenario can have more requests than the instance
			lookA.was_served[i] = simulator.was_served[i];
			lookA.was_revealed[i] = simulator.was_revealed[i];
			lookA.was_rejected[i] = simulator.was_rejected[i];
			lookA.was_accepted[i] = simulator.was_accepted[i];
			
		}
		
		for(int i = 0; i < simulator.workers_destinations.length; i++) {
			
			ArrayList<Integer> actual_route = new ArrayList<Integer>();
			ArrayList<Integer> status_route = new ArrayList<Integer>();
			
			for(Integer route_step : simulator.actual_routes.get(i)) {
				actual_route.add(route_step);
			}
			for(Integer route_step : simulator.status_routes.get(i)) {
				status_route.add(route_step);
			}
			
			lookA.actual_routes.put(i, actual_route); 
			lookA.status_routes.put(i, status_route);
			lookA.departure_times.put(i, simulator.departure_times.get(i));
			
		}
		
		
		
	}
	
	/**
	 * This method computes key metrics to each stop in a route
	 * @param r
	 */
	public Route computeRouteMetricsAtEachStepNew(Route r) {
		
		// Get the route chain a more friendly format:
		
			String chain = convertChainToFormat(r);
			r.setAttribute(RouteAttribute.CHAIN_FORMAT, chain);
			if((boolean) r.getAttribute(RouteAttribute.IS_BACK_TRIP)) {
				chain = "(0-0)";
			}
			
		// Compute key metrics: 
			
			// Initialize the metrics:
			
				int start_node = (int)r.getAttribute(RouteAttribute.START_NODE);
				double current_time = (double)r.getAttribute(RouteAttribute.START_TIME);
				double current_walk_dis = (double)r.getAttribute(RouteAttribute.START_WALK_DISTANCE);
				double current_time_subtour = 0.0;
				int current_park_spot = -1;
				ArrayList<Integer> stops = new ArrayList<Integer>();
				ArrayList<Double> arrival_times = new ArrayList<Double>();
				ArrayList<Integer> arrival_parking_spots = new ArrayList<Integer>();
				ArrayList<Double> arrival_walk_dists = new ArrayList<Double>();
				ArrayList<Double> arrival_time_subtour = new ArrayList<Double>();
				 
			// Iterate over the arcs in the route:
				
				String[] route_parts = chain.split(";");
				String first_arc = route_parts[0];
				String[] first_parts = first_arc.split("-");
				if(first_parts.length == 1) {
					first_parts = first_arc.split("_");
					route_parts[0] = "("+start_node+"_"+first_parts[1]+")";
					
				}else {
					route_parts[0] = "("+start_node+"-"+first_parts[1]+")";
					
				}
				for(String arc : route_parts) {
					arc = arc.replace("(", "");
					arc = arc.replace(")", "");
					String[] arc_parts = arc.split("-");
					if(arc_parts.length > 1) { //Driving arc:
						
						int tail = Integer.parseInt(arc_parts[0]);
						int head = Integer.parseInt(arc_parts[1]);
						
						current_park_spot = -1;
						current_time_subtour = 0;
						
						stops.add(tail);
						arrival_times.add(current_time);
						arrival_parking_spots.add(current_park_spot);
						arrival_walk_dists.add(current_walk_dis);
						arrival_time_subtour.add(current_time_subtour);
						current_time += data.arcs.get((tail)+"-"+(head)).getTime() + data.getService_times().get(head);
						
					}else { //Walking arc:
						
						arc_parts = arc.split("_");
						int tail = Integer.parseInt(arc_parts[0]);
						int head = Integer.parseInt(arc_parts[1]);
						
						
						stops.add(Integer.parseInt(arc_parts[0]));
						arrival_times.add(current_time);
						arrival_parking_spots.add(current_park_spot);
						arrival_walk_dists.add(current_walk_dis);
						arrival_time_subtour.add(current_time_subtour);
						
						if(current_park_spot == -1) {
							current_park_spot = tail;
						}
						
						
						if(current_park_spot != head) {
							current_time += data.arcs.get((tail)+"_"+(head)).getTime() + data.getService_times().get(head);
							current_time_subtour += data.arcs.get((tail)+"_"+(head)).getTime() + data.getService_times().get(head);
							current_walk_dis += data.arcs.get((tail)+"_"+(head)).getDistance();
							
							
						}else {
							current_time += data.arcs.get((tail)+"_"+(head)).getTime();
							current_time_subtour += data.arcs.get((tail)+"_"+(head)).getTime();
							current_walk_dis += data.arcs.get((tail)+"_"+(head)).getDistance();
							current_park_spot = -1;
						}
						
					}
				}
				
				stops.add(0);
				arrival_times.add(current_time);
				arrival_parking_spots.add(current_park_spot);
				arrival_walk_dists.add(current_walk_dis);
				arrival_time_subtour.add(current_time_subtour);
				
		// Store the attributes in the route:
				
		r.setAttribute(RouteAttribute.STOPS, stops);
		r.setAttribute(RouteAttribute.ARRIVAL_TIMES, arrival_times);
		r.setAttribute(RouteAttribute.ARRIVAL_WALK_DISTS, arrival_walk_dists);
		r.setAttribute(RouteAttribute.ARRIVAL_TIME_SUBTOUR, arrival_time_subtour);
		r.setAttribute(RouteAttribute.PARKING_SPOTS, arrival_parking_spots);
		
		// Return the route:
		
		return r;
	}
	
	/**
	 * This method takes a route and builds the route in the format (tail-head);(tail2_head2);...
	 * @param r
	 * @return
	 */
	public String convertChainToFormat(Route r) {
		
		//Create a new RoutePattern and add it to the pool:
		
		int[] pattern = new int[data.number_scheduled+data.number_ondemand];
		ArrayList<Integer> arrayL = new ArrayList<Integer>();
		
		for(Integer pos : r.getRoute()) {
			if(pos > 0) {
				pattern[pos-1] = 1;
			}
			arrayL.add(pos);
		}
		
		String chain_format = "";
		String chain = (String)r.getAttribute(RouteAttribute.CHAIN);
		int start_node = (int)r.getAttribute(RouteAttribute.START_NODE);
		int number_driving = 0;
		
		if(!chain.equals("NotApplicable")){
			chain = chain.replace(" 0 ", " "+0+" ");
			chain = chain.replace("CD", ""+0);
			chain = chain.replace(" ", "");
			String[] parts = chain.split("[||]");
			
			for(int pos = 0; pos < parts.length; pos++) {
				if(parts[pos].length() > 0) {
					
					// Only driving:
					
						if(parts[pos].contains("->") && !parts[pos].contains("---")) {
						
							parts[pos] = parts[pos].replace("->", ";");
							String[] arcParts = parts[pos].split("[;]");
							for(int arc = 0; arc < arcParts.length-1; arc++) {
								if(!arcParts[arc].equals(arcParts[arc+1])) {
									chain_format+="("+arcParts[arc]+"-"+arcParts[arc+1]+");";
									number_driving++;
								}
							}
							
						}
					
					// Only walking:
					
						if(!parts[pos].contains("->") && parts[pos].contains("---")) {
						
							parts[pos] = parts[pos].replace("---", ";");
							String[] arcParts = parts[pos].split("[;]");
							for(int arc = 0; arc < arcParts.length-1; arc++) {
								chain_format+="("+arcParts[arc]+"_"+arcParts[arc+1]+");";
							}
							
						}
					
					// Mix between driving and walking:
					
						if(parts[pos].contains("->") && parts[pos].contains("---")) {
							parts[pos] = parts[pos].replace("---", ";");
							parts[pos] = parts[pos].replace("->", ":");
							
							int posInString = 0;
							String tail = "";
							String head = "";
							int mode = -1;
							int lastPos = -1;
							while(posInString < parts[pos].length()) {
								if(mode == -1) {
									if(parts[pos].charAt(posInString) == ':') {
										mode = 1;
										lastPos = posInString;
									}
									if(parts[pos].charAt(posInString) == ';') {
										mode = 2;
										lastPos = posInString;
									}
								}else {
									if(parts[pos].charAt(posInString) == ':') {
										if(!tail.equals(head)) {
											if(mode == 1) {
												chain_format+="("+tail+"-"+head+");";
												number_driving++;
											}else {
												chain_format+="("+tail+"_"+head+");";
											}
										}
										posInString = lastPos;
										mode = -1;
										tail = "";
										head = "";
									}
									if(parts[pos].charAt(posInString) == ';') {
										if(!tail.equals(head)) {
											if(mode == 1) {
												chain_format+="("+tail+"-"+head+");";
												number_driving++;
											}else {
												chain_format+="("+tail+"_"+head+");";
											}
										}
										posInString = lastPos;
										mode = -1;
										tail = "";
										head = "";
									}
								}
								
								if(mode == -1 && !(parts[pos].charAt(posInString) == ':') && !(parts[pos].charAt(posInString) == ';')) {
									tail += parts[pos].charAt(posInString);
								}else {
									if(!(parts[pos].charAt(posInString) == ':') && !(parts[pos].charAt(posInString) == ';')) {
										head += parts[pos].charAt(posInString);
									}
								}
								
								
								
								posInString++;
							}
							if(!tail.equals(head)) {
								if(mode == 1) {
									chain_format+="("+tail+"-"+head+");";
									number_driving++;
								}else {
									chain_format+="("+tail+"_"+head+");";
								}
							}
							
							
						}
					
				}
			
			}
			if(number_driving == 0) {
				parts = chain_format.split(";");
				String last_part = parts[parts.length-1];
				String[] arc_comp = last_part.replace("(", "").replace(")", "").split("_");
				chain_format = "";
				for(int i = 0; i < parts.length-1;i++) {
					chain_format += parts[i]+";";
				}
				chain_format += "("+arc_comp[0]+"_"+start_node+")";
				chain_format += ";("+start_node+"-"+0+");";
				
	 		}
			chain_format = chain_format.replace("(0_", ("("+start_node+"_"));
			chain_format = chain_format.replace("_0)", ("_"+start_node+")"));
			chain_format = chain_format.replace("(0-", ("("+start_node+"-"));
		}else {
			chain_format = (String)r.getAttribute(RouteAttribute.CHAIN_FORMAT);
		}
		
		
		return chain_format;
	}
}
