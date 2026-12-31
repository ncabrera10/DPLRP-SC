package simulation;

import dataStructures.Arc;
import dataStructures.DataHandler;
import dataStructures.Event;
import distanceMatrices.DepotToAllDrivingDistanceMatrix;
import distanceMatrices.DepotToAllDrivingTimesMatrix;
import distanceMatrices.DepotToAllWalkingDistanceMatrix;
import distanceMatrices.DepotToAllWalkingTimesMatrix;
import distanceMatrices.DepotToNewRequestDrivingDistanceMatrix;
import distanceMatrices.DepotToNewRequestDrivingTimesMatrix;
import distanceMatrices.DepotToNewRequestWalkingDistancesMatrix;
import distanceMatrices.DepotToNewRequestWalkingTimesMatrix;
import distanceMatrices.DepotToScheduledDrivingDistanceMatrix;
import distanceMatrices.DepotToScheduledDrivingTimesMatrix;
import distanceMatrices.DepotToScheduledWalkingDistancesMatrix;
import distanceMatrices.DepotToScheduledWalkingTimesMatrix;
import distanceMatrices.RouteToOndemandDrivingDistanceMatrix;
import distanceMatrices.RouteToOndemandDrivingTimesMatrix;
import distanceMatrices.RouteToOndemandWalkingDistanceMatrix;
import distanceMatrices.RouteToOndemandWalkingTimesMatrix;
import com.gurobi.gurobi.GRB;
import com.gurobi.gurobi.GRBEnv;
import com.gurobi.gurobi.GRBException;
import msh.AssemblyFunction;
import msh.FutureRequests;
import msh.InitialSolutionMyopicAssembler;
import msh.InitialSolutionPotentialBasedAssembler;
import msh.InsertionSampling;
import msh.MSH;
import msh.OrderFirstSplitSecondSampling;
import msh.ReoptimizeSolutionMinTotalTime;
import msh.ReoptimizeSolutionPotential;
import parameters.GlobalParameters;
import split.BestInsertor;
import split.InsertorConditionalIdle;
import split.SplitConditional;
import split.SplitPLRP;
import split.SplitPLRPAll;
import util.GeographicCalculator;
import core.Split;
import core.VRPSolution;

import java.io.File;
import java.io.FileNotFoundException;
import java.io.FileWriter;
import java.io.IOException;
import java.io.PrintWriter;
import java.text.DecimalFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.Random;

import core.ArrayDistanceMatrix;
import core.InsertionHeuristic;
import core.InsertionSamplingHeuristic;
import core.Insertor;
import core.NNHeuristic;
import core.OrderFirstSplitSecondHeuristic;
import core.Route;
import core.RouteAttribute;
import core.RoutePool;

/**
 * This class holds the main logic for solving the MDP using the re-optimization procedure
 * 
 * @author nicolas.cabrera-malik
 *
 */
public class Simulator {

	/**
	 * Object that contains the instance information
	 */
	private final DataHandler data;
	
	/*
	 * Current time in the simulation in minutes
	 */
	public double elapsed_time;
	
	/**
	 * Current event
	 */
	public int event_id;
	
	/**
	 * Current objective function: How many on-demand tasks have been accepted
	 */
	public double objective_function;
	
	/**
	 * The current routing plan
	 */
	public VRPSolution routing_plan;
	
	/**
	 * Number of tasks: revealed
	 */
	
	public int number_tasks_revealed;
	
	/**
	 * Number of tasks: rejected
	 */
	
	public int number_tasks_rejected;
	
	/**
	 * ID's of the rejected tasks
	 */
	
	public ArrayList<Integer> rejected_tasks_ids;
	
	/**
	 * ID's of the accepted tasks
	 */
	
	public ArrayList<Integer> accepted_tasks_ids;
	
	/**
	 * ID's of the new tasks
	 */
	
	public ArrayList<Integer> new_tasks_ids;
	
	/**
	 * State variables
	 */
	
	/**
	 * Number of idle workers at the current elapsed time
	 */
	public int idle_workers;
	
	/**
	 * Vector that contains the current workers destinations. It can take the value of 0 if the worker is still 
	 * in the depot, or if it is going towards it
	 */
	public int[] workers_destinations;
	
	/**
	 * Vector that contains the expected arrival time to the current worker destination.
	 */
	public double[] workers_arrival_times_destinations;
	
	/**
	 * Vector that stores the current time available for a walking subtour for each worker
	 */
	public double[] workers_available_time_subtour;
	
	/**
	 * Vector that stores the distance that can still be covered on foot by each worker
	 */
	public double[] workers_available_walk_distance;
	
	/**
	 * Vector that stores the current parking spots (if any)
	 */
	public int[] workers_parking_spots;
	
	/**
	 * Vector that stores the status of each task. Has it already been served?
	 */
	public int[] was_served;
	
	/**
	 * Vector that stores the status of each task. Has it already been revealed?
	 */
	public int[] was_revealed;
	
	/**
	 * Vector that stores the status of each task. Has it already been rejected?
	 */
	public int[] was_rejected;
	
	/**
	 * Vector that stores the status of each task. Has it already been accepted?
	 */
	public int[] was_accepted;
	
	/**
	 * Vector that stores the status of each worker: Has already return to the depot?
	 */
	public int[] workers_returned_to_depot;
	
	/**
	 * Vector that stores the status of each worker. Has already departed from the depot or is it still idle?
	 */
	public int[] workers_departed_from_depot;
	
	/**
	 * Vector that stores the status of each worker. Has already departed from the depot or is it still idle?
	 */
	public int[] workers_at_the_depot;
	
	
	/**
	 * Vector that stores the status of each worker. Has already departed from the depot or is it still idle?
	 */
	public double[] workers_last_arrival_the_depot;

	
	/**
	 * Hashmap that stores an arraylist for each worker with the stops made during the day
	 */
	public HashMap<Integer,ArrayList<Integer>> actual_routes;
	
	/**
	 * Hashmap that stores an arraylist for each worker with the stops made during the day
	 */
	public HashMap<Integer,ArrayList<Integer>> status_routes;
	
	/**
	 * Hashmap that stores the departure time of each worker
	 */
	public HashMap<Integer,Double> departure_times;
	
	/**
	 * Hashmap that stores the waiting time at the depot of each worker
	 */
	public HashMap<Integer,Double> waiting_times_at_depot;
	
	/**
	 * Hashmap that stores the arrival time at the depot of each worker
	 */
	public HashMap<Integer,Double> arrival_times;
	
	/**
	 * Gurobi environment
	 */
	
	public GRBEnv grb_env;
	
	/**
	 * One line per on-demand request, with the decision taken when it arrived (see DECISIONS_HEADER)
	 */
	public final ArrayList<String> decisions = new ArrayList<String>();
	
	/**
	 * Feasible: 1 if a plan that serves the request was found.
	 * ValueAccepting and ValueRejecting: average over the scenarios, where accepting includes the request itself. 
	 * They are NA if the acceptance policy was not evaluated (greedy policy or infeasible request).
	 */
	public static final String DECISIONS_HEADER = "Event;Time;Request;Feasible;ValueAccepting;ValueRejecting;Accepted;DecisionTime";
	
	/**
	 * Trips made by the workers, with the time at which each one leaves and completes the next stop (service included)
	 */
	public ArrayList<String> trips = new ArrayList<String>();
	
	public static final String TRIPS_HEADER = "Worker;From;To;Mode;Departure;Completion";
	
	/**
	 * Completion time of the last trip recorded for each worker
	 */
	private double[] workers_last_trip = new double[GlobalParameters.NUMBER_WORKERS];
	
	/**
	 * Information of the last decision, kept only to write it in the list of decisions
	 */
	private boolean last_was_feasible;
	private boolean last_was_accepted;
	private String last_values;
	
	/**
	 * This method creates a new Simulator.
	 * @param data
	 */
	public Simulator(DataHandler data) {
		try {
			this.grb_env = new GRBEnv(true);
			this.grb_env.set(GRB.IntParam.OutputFlag,0);
			this.grb_env.start();
		} catch (GRBException e) {
			System.out.println("Problem creating the gurobi enviroment");
			e.printStackTrace();
			System.exit(0);
		}
		this.data = data;
		objective_function = 0;
		elapsed_time = 0;
		rejected_tasks_ids = new ArrayList<Integer>();
		accepted_tasks_ids = new ArrayList<Integer>();
		new_tasks_ids = new ArrayList<Integer>();
		number_tasks_rejected = 0;
		number_tasks_revealed = 0;
		workers_destinations = new int[GlobalParameters.NUMBER_WORKERS];
		workers_arrival_times_destinations = new double[GlobalParameters.NUMBER_WORKERS];
		workers_available_time_subtour = new double[GlobalParameters.NUMBER_WORKERS];
		workers_available_walk_distance = new double[GlobalParameters.NUMBER_WORKERS];
		workers_parking_spots = new int[GlobalParameters.NUMBER_WORKERS];
		workers_returned_to_depot = new int[GlobalParameters.NUMBER_WORKERS];
		workers_departed_from_depot = new int[GlobalParameters.NUMBER_WORKERS];
		workers_at_the_depot = new int[GlobalParameters.NUMBER_WORKERS]; 
		workers_last_arrival_the_depot = new double[GlobalParameters.NUMBER_WORKERS]; 
		was_accepted = new int[data.number_ondemand+data.number_scheduled+1];
		was_served = new int[data.number_ondemand+data.number_scheduled+1];
		was_revealed = new int[data.number_ondemand+data.number_scheduled+1];
		was_revealed[0] = 1;
		was_rejected = new int[data.number_ondemand+data.number_scheduled+1];
		actual_routes = new HashMap<Integer,ArrayList<Integer>>();
		status_routes = new HashMap<Integer,ArrayList<Integer>>();
		departure_times = new HashMap<Integer,Double>();
		waiting_times_at_depot = new HashMap<Integer,Double>();
		arrival_times = new HashMap<Integer,Double>();
		
		for(int i = 0; i <GlobalParameters.NUMBER_WORKERS; i++) {
			actual_routes.put(i, new ArrayList<Integer>());
			status_routes.put(i, new ArrayList<Integer>());
			actual_routes.get(i).add(0);
			status_routes.get(i).add(-1);
			waiting_times_at_depot.put(i,0.0);
			arrival_times.put(i, 0.0);
		}
	}
	
	/**
	 * This method emulates the re-optimize policy.
	 * 
	 * To re-optimize the routing plan it uses the Multi-space sampling heuristic
	 * 
	 */
	public void simulate_policy_reoptimize() {
		
		if(GlobalParameters.PRINT_IN_CONSOLE) {
			System.out.println("Simulation about to start..");
		}
		
		// Iterate over the events: (Advance the clock)
		
		for(Event current_event : data.events) {
			
			// Update the event counter:
			
			event_id++;
			
			
			
			// If the event is the start: Build the initial solution:
			
				if(current_event.getDescription().equals("Start")) {
					
					// Add the scheduled tasks to the set of accepted tasks:
					
					for(int i = 1; i <= data.number_scheduled; i++) {
						
						accepted_tasks_ids.add(i);
						was_revealed[i] = 1;
						was_accepted[i] = 1;
						
					}
					
					// Build the initial solution using the MSH:
					
					try {
						this.buildInitialSolution();
					}catch(Exception e) {
						System.out.println("Problem building the initial solution");
						e.printStackTrace();
						System.exit(0);
					}
					
					if(GlobalParameters.PRINT_IN_CONSOLE) {
						System.out.println("-----------------------------------------------------------------");
						System.out.println("");
					}
				}
				
			// If the event is the arrival of a new request:
				
				if(current_event.getDescription().equals("OnDemandArrival")) {
					
					// Update the clock:
					
						elapsed_time = current_event.getClock_time();
					
						if(GlobalParameters.PRINT_IN_CONSOLE) {
							System.out.println("\tA new request arrived at "+elapsed_time+" min");
							System.out.println("\t\tCurrent objective function: "+this.objective_function);
						}
						
					// Update the number of revealed tasks:
						
						number_tasks_revealed++;
						was_revealed[current_event.getNode().id] = 1;
						
					// Update of the routes: Where are we now?
						
						computeCurrentLocationsNew();
						
					// Compute the list of nodes to be considered in the re-opt process:
						
						ArrayList<Integer> notServed = computeNodesNotServedNorRejected();
						
					// Apply the policy: re-optimize accept-all 
						
						try {
							if(GlobalParameters.PRINT_IN_CONSOLE) {
								System.out.println("\t\tTasks that have not been completed but have not been rejected yet: "+notServed.toString());
							}
							
							// Print the status of the tasks:
							
							if(GlobalParameters.PRINT_IN_CONSOLE) {
								this.printCurrentTasksStatus();
							}
							
							// Starts the clock:
							
								Double ITime = (double) System.nanoTime();	
							
							// Run the reoptimization subproblem:
							
								reoptimizeCurrentSolution(notServed);
							
							// Stops the clock:
								
								Double FTime = (double) System.nanoTime();	
								
							// Computes the computational time:
								
								Double compTime = ((FTime-ITime)/1000000000);
								
							// Stores the cpu time of the subproblem:
								
								data.stats.addTime(compTime);
								
							// Stores the decision:
								
								decisions.add(event_id+";"+elapsed_time+";"+current_event.getNode().id+";"+(last_was_feasible ? 1:0)+";"+last_values+";"+(last_was_accepted ? 1:0)+";"+compTime);
								
						}catch(Exception e) {
							
							System.out.println("Error while re-opt "+current_event);
							e.printStackTrace();
							System.exit(0);
							
						}
						
						if(GlobalParameters.PRINT_IN_CONSOLE) {
							System.out.println("-----------------------------------------------------------------");
							System.out.println("");
						}
						
				}
				
			// If the event is the end:
					
				if(current_event.getDescription().equals("End")) {
					
					// Update the clock:
					
						elapsed_time = current_event.getClock_time();
				
						if(GlobalParameters.PRINT_IN_CONSOLE) {
							System.out.println("\tLast event at "+elapsed_time+" min");
							System.out.println("\tCurrent objective function: "+this.objective_function);
						}
					// Update of the routes: Where are we now?
					
						computeCurrentLocationsNew();
						
						for(Route route : routing_plan.getRoutes()) {
							recordTrips(route, Double.POSITIVE_INFINITY);
						}
					
					// Compute the list of nodes to be considered in the re-opt process:
					
						ArrayList<Integer> notServed = computeNodesNotServedNorRejected();
						
						if(GlobalParameters.PRINT_IN_CONSOLE) {
							System.out.println("\t\tTasks that have not been completed but have not been rejected yet: "+notServed.toString());
						}
				
					// Print the status of the tasks:
						
						if(GlobalParameters.PRINT_IN_CONSOLE) {
							this.printCurrentTasksStatus();
						}
						
						if(GlobalParameters.PRINT_IN_CONSOLE) {
							System.out.println("-----------------------------------------------------------------");
							System.out.println("");
						}
				}
				
				
			// Print the current routing plan:
				
				if(GlobalParameters.PRINT_ALL_ROUTING_PLANS) {
					try {
						printCurrentRoutingPlan();		
					}catch(Exception e) {
						System.out.println("Problem printing the current routing plan");
						e.printStackTrace();
						System.exit(0);
					}
				}
				
				
		}
		
	}
	
	/**
	 * This method prints the current routing plan in a txt file. 
	 * If the folder in which the file will be printed does not exist, the method creates it.
	 * 
	 * @throws FileNotFoundException
	 */
	@SuppressWarnings("unchecked")
	public void printCurrentRoutingPlan() throws FileNotFoundException {
		
		// Store the name of the folder:
		
		    String directoryName = GlobalParameters.RESULT_FOLDER+data.getData_file();
		    directoryName = directoryName.replace(".txt", "");
		   
		// Checks if the folder exists:
		    
		    File directory = new File(directoryName);
		    if (! directory.exists()){
		        directory.mkdir();
		    }
		    
		// If the routing plan is not empty:
		    
		    if(routing_plan.getRoutes().size() > 0 ) {
		    	
		    	// Creates a new print writer:
			    
			    	PrintWriter pw = new PrintWriter(new File(directoryName+"/0"+this.event_id+"_RoutingPlan_"+this.elapsed_time+".txt"));
			
			    // Iterates over the routes in the routing plan:
			    
				    for(Route route : routing_plan.getRoutes()) {
				    	
				    	// Captures the stops, the arrival times and the parking status at each stop:
				    	
							ArrayList<Integer> stops = (ArrayList<Integer>) route.getAttribute(RouteAttribute.STOPS);
					    	ArrayList<Double>  arrival_times = (ArrayList<Double>) route.getAttribute(RouteAttribute.ARRIVAL_TIMES);
					    	ArrayList<Integer> parking_sit = (ArrayList<Integer>) route.getAttribute(RouteAttribute.PARKING_SPOTS);
							
				    	// Retrieves the worker id:
				    	
				    		int worker = (int)route.getAttribute(RouteAttribute.WORKER_ID);
				    	
				    	// Initializes the current parking spot and the parking status:
				    	
							int parking_spot = -1;
							boolean returned_to_parking = false;
							
						// Iterates over the stops in the route:
						
					    	for(int i = 1 ; i < stops.size(); i++) {
					    		
					    		// If the arrival time to the current stop is larger than the current time:
					    		
					    		if(arrival_times.get(i) > this.elapsed_time) {
					    			
					    			// Check if the car is parked:
					    			
					    			if(parking_sit.get(i) == -1 && !returned_to_parking) {
					    				pw.println((stops.get(i-1)+1)+";"+(stops.get(i)+1)+";"+1+";"+worker); // Print a driving arc
					    			}else {
					    				pw.println((stops.get(i-1)+1)+";"+(stops.get(i)+1)+";"+2+";"+worker); // Print a walking arc
					    				if(stops.get(i) == parking_spot) {
					    					returned_to_parking = false;
					    					parking_spot = -1;
					    				}else {
					    					if(parking_spot == -1) {
					    						parking_spot = stops.get(i-1);
					    					}
					    					returned_to_parking = true;
					    				}
					    				
					    			}
					    			
					    			
					    		}
					    		
					    	}
				    	
				    }
				    
				// Closes the print writer
				    
				    pw.close();
			    
			    // Print the status of the nodes:
			    
				    // Creates a new print writer:
				    
				    	PrintWriter pw2 = new PrintWriter(new File(directoryName+"/0"+this.event_id+"_Status_"+this.elapsed_time+".txt"));
					
				    // Iterates over all the tasks:
				    
					    for(int i = 1; i < was_served.length; i++) {
					    	
					    	if(was_revealed[i] == 0) {
					    		pw2.println((i+1)+";"+"Hidden");
					    	}else {
					    		if(was_accepted[i] == 1) {
					    			pw2.println((i+1)+";"+"Accepted");	
					    		}else {
					    			pw2.println((i+1)+";"+"Rejected");
							    	
					    		}
					    	}
					    
					    }
			    
				    // Closes the print writer:
				    
					    pw2.close();
		    }
		 
		    
		   
	}
	
	/**
	 * This method prints 4 lines with the status of each task at a given time. 
	 * 
	 * Each line contains information regarding the accepted tasks,
	 * the rejected tasks, the completed tasks, and the revealed tasks. 
	 * 
	 * This method is only used when the option of printing in console is selected by the user.
	 */
	public void printCurrentTasksStatus() {
		
		// Initialize arrays:
		
			ArrayList<Integer> accepted = new ArrayList<Integer>();
			ArrayList<Integer> rejected = new ArrayList<Integer>();
			ArrayList<Integer> revealed = new ArrayList<Integer>();
			ArrayList<Integer> completed = new ArrayList<Integer>();
			
		// Populate the arrays:
		
			for(int i=1; i < was_accepted.length; i++) {
				if(was_accepted[i] == 1) {
					accepted.add(i);
				}
				if(was_rejected[i] == 1) {
					rejected.add(i);
				}
				if(was_revealed[i] == 1) {
					revealed.add(i);
				}
				if(was_served[i] == 1) {
					completed.add(i);
				}
			}
		
		// Print information in console:
		
			System.out.println("\tAccepted tasks:"+accepted.toString());
			System.out.println("\tRejected tasks:"+rejected.toString());
			System.out.println("\tCompleted tasks:"+completed.toString());
			System.out.println("\tRevealed tasks:"+revealed.toString());

	
	}
	
	/**
	 * This method re-optimizes the current routing plan using the multi-space sampling heuristic.
	 * 
	 * @param notServed
	 * @throws IOException
	 * @throws InterruptedException 
	 */
	@SuppressWarnings("unchecked")
	public void reoptimizeCurrentSolution(ArrayList<Integer> notServed) throws IOException, InterruptedException {
		
		if(GlobalParameters.PRINT_IN_CONSOLE) {
			System.out.println("\t\tStarting to re-optimize the current solution...");
		}
		
		// Multi-space sampling heuristic implementation:
		
			// 1. Initialize the distance matrices:
		
				// Matrices that include all unserved requests, the new request, and the depot:
				
					HashMap<Integer,ArrayDistanceMatrix> driving_distances = new HashMap<Integer,ArrayDistanceMatrix>();
					HashMap<Integer,ArrayDistanceMatrix> driving_times = new HashMap<Integer,ArrayDistanceMatrix>();
					HashMap<Integer,ArrayDistanceMatrix> walking_distances = new HashMap<Integer,ArrayDistanceMatrix>();
					HashMap<Integer,ArrayDistanceMatrix> walking_times = new HashMap<Integer,ArrayDistanceMatrix>();
					
				// Matrices that only include the requests in a route, the new request, and the depot:
					
					HashMap<Integer,ArrayDistanceMatrix> walking_distances_route = new HashMap<Integer,ArrayDistanceMatrix>();
					HashMap<Integer,ArrayDistanceMatrix> driving_distances_route = new HashMap<Integer,ArrayDistanceMatrix>();
					HashMap<Integer,ArrayDistanceMatrix> driving_times_route = new HashMap<Integer,ArrayDistanceMatrix>();
					HashMap<Integer,ArrayDistanceMatrix> walking_times_route = new HashMap<Integer,ArrayDistanceMatrix>();
					
				// Matrices that only include the depot and the new request:
					
					HashMap<Integer,ArrayDistanceMatrix> walking_distances_newreq = new HashMap<Integer,ArrayDistanceMatrix>();
					HashMap<Integer,ArrayDistanceMatrix> driving_distances_newreq = new HashMap<Integer,ArrayDistanceMatrix>();
					HashMap<Integer,ArrayDistanceMatrix> driving_times_newreq = new HashMap<Integer,ArrayDistanceMatrix>();
					HashMap<Integer,ArrayDistanceMatrix> walking_times_newreq = new HashMap<Integer,ArrayDistanceMatrix>();
			
			// Compute the distance matrices:
					
				// Iterate over each worker:
					
					for(int worker = 0 ; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
						
						driving_distances.put(worker, new DepotToAllDrivingDistanceMatrix(data,notServed,workers_destinations[worker]));
						walking_distances.put(worker, new DepotToAllWalkingDistanceMatrix(data,notServed,workers_destinations[worker]));
						driving_times.put(worker, new DepotToAllDrivingTimesMatrix(data,notServed,workers_destinations[worker]));
						walking_times.put(worker, new DepotToAllWalkingTimesMatrix(data,notServed,workers_destinations[worker]));

						if(workers_at_the_depot[worker] == 1) { //If the worker is at the depot:
							
							driving_distances_newreq.put(worker, new DepotToNewRequestDrivingDistanceMatrix(data,notServed));
							driving_times_newreq.put(worker, new DepotToNewRequestDrivingTimesMatrix(data,notServed));
							walking_times_newreq.put(worker, new DepotToNewRequestWalkingTimesMatrix(data,notServed));
							walking_distances_newreq.put(worker, new DepotToNewRequestWalkingDistancesMatrix(data,notServed));
	
						}
						
					}
					
				// Iterate over every route in the routing plan:
					
					for(Route route : routing_plan.getRoutes()) {
						
						int worker = (int)route.getAttribute(RouteAttribute.WORKER_ID);
						driving_distances_route.put(worker, new RouteToOndemandDrivingDistanceMatrix(data,notServed,workers_destinations[worker],(ArrayList<Integer>)route.getAttribute(RouteAttribute.STOPS)));
						driving_times_route.put(worker, new RouteToOndemandDrivingTimesMatrix(data,notServed,workers_destinations[worker],(ArrayList<Integer>)route.getAttribute(RouteAttribute.STOPS)));
						walking_times_route.put(worker, new RouteToOndemandWalkingTimesMatrix(data,notServed,workers_destinations[worker],(ArrayList<Integer>)route.getAttribute(RouteAttribute.STOPS)));
						walking_distances_route.put(worker, new RouteToOndemandWalkingDistanceMatrix(data,notServed,workers_destinations[worker],(ArrayList<Integer>)route.getAttribute(RouteAttribute.STOPS)));
						
					}
						
			// 2. Initializes an array to store all the route pools. We will have one pool for each worker/tspHeuristic
						
				ArrayList<RoutePool> pools = new ArrayList<RoutePool>();			
					
			// 3. Creates an assembler:
				
				AssemblyFunction assembler = null;
				
				if(GlobalParameters.ROUTING_POLICY.equals("MI") || GlobalParameters.ROUTING_POLICY.equals("MS")) {
					assembler = new ReoptimizeSolutionMinTotalTime(this.grb_env,this.routing_plan,(data.number_scheduled+data.number_ondemand+1),true,was_accepted,was_served,was_revealed,was_rejected, idle_workers,workers_departed_from_depot,workers_returned_to_depot,workers_at_the_depot,event_id);//GUROBI
				}
				if(GlobalParameters.ROUTING_POLICY.equals("PI") || GlobalParameters.ROUTING_POLICY.equals("PS")) {
					assembler = new ReoptimizeSolutionPotential(this.grb_env,this.routing_plan,data,this.elapsed_time,(data.number_scheduled+data.number_ondemand+1),true,was_accepted,was_served,was_revealed,was_rejected, idle_workers,workers_departed_from_depot,workers_returned_to_depot,workers_at_the_depot,event_id,this::computeRouteMetrics);//GUROBI
				}
				
				
				
				if(assembler == null) {
					System.out.println("The user must select one of the available assemblers: D, T or MT");
					System.out.println("Please check the configuration file");
					System.exit(0);
				}
				
				
			// 4. Initializes the MSH object with the assembler and the # of threads:
				
				MSH msh = new MSH(assembler,GlobalParameters.THREADS);	
				
			// 5. Initializes the split algorithm: 
				
				// Build an arraylist with the service times, while considering only the unserved nodes:
				
					ArrayList<Double> service_times = new ArrayList<Double>();
					for(Integer node : notServed) {
						
						service_times.add(data.getService_times().get(node));
						
					}
				
				// Initializes the data structures to store the splits algorithms and the insert sampling functions:
					
					HashMap<Integer,Split> splits = new HashMap<Integer,Split>();
					HashMap<Integer,Insertor> insertors = new HashMap<Integer,Insertor>();
					HashMap<Integer,Insertor> insertors_idle = new HashMap<Integer,Insertor>();
					
				// For each worker it creates a split and an insert sampling function:
					
					for(int worker = 0 ; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
						
						Split split = new SplitConditional(driving_distances.get(worker),driving_times.get(worker),walking_distances.get(worker),walking_times.get(worker),GlobalParameters.ROUTE_DURATION_LIMIT-workers_arrival_times_destinations[worker],GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT-workers_available_walk_distance[worker],service_times,notServed,worker,workers_destinations[worker],data.number_scheduled+1);	
						splits.put(worker, split);
							
						if(workers_at_the_depot[worker] == 1) {
							Insertor insertor = new InsertorConditionalIdle(driving_distances_newreq.get(worker),driving_times_newreq.get(worker),walking_times_newreq.get(worker),GlobalParameters.ROUTE_DURATION_LIMIT-workers_arrival_times_destinations[worker],GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT-workers_available_walk_distance[worker],data.getService_times(),notServed,worker,workers_destinations[worker],data.number_scheduled+1);
							insertors_idle.put(worker, insertor);
						}
						
					}
				
				// For each route it creates an insert sampling function:
					
					for(Route route : this.routing_plan.getRoutes()) {
						
						int worker = (int) route.getAttribute(RouteAttribute.WORKER_ID);
						Insertor insertor;
						boolean start_walk_done = BestInsertor.hasWalkedFrom(workers_destinations[worker],actual_routes.get(worker),status_routes.get(worker));
						insertor = new BestInsertor(driving_distances_route.get(worker),driving_times_route.get(worker),walking_distances_route.get(worker),walking_times_route.get(worker),workers_arrival_times_destinations[worker],workers_available_walk_distance[worker],data.getService_times(),notServed.get(notServed.size()-1),worker,workers_destinations[worker],data.number_scheduled+1,start_walk_done);
						insertors.put(worker, insertor);
										
					}

			// 6. Number of iterations for each sampling function:
				
				int num_iterations = (int) Math.ceil(GlobalParameters.MSH_NUM_ITERATIONS/(8*GlobalParameters.NUMBER_WORKERS));
				if(num_iterations < 1) {
					num_iterations = 1;
				}
				
			// 7. Set-up of the sampling functions: 
				
					
				if(GlobalParameters.ROUTING_POLICY.equals("MS") || GlobalParameters.ROUTING_POLICY.equals("PS")) {
					
					// With a high level of randomization:
					
						this.addSamplingFunctionsHighSEVariant(driving_distances,pools,msh,splits,num_iterations);
					
					// With a low level of randomization:
					
						this.addSamplingFunctionsLowSEVariant(driving_distances,pools,msh,splits,num_iterations);
						
					// The insertion functions:
					
						this.addSamplingFunctionsInsertion(driving_distances, pools, msh, insertors, 1);
					
					// The insertion functions for the idle workers:
					
						this.addSamplingFunctionsInsertion_idle(driving_distances_newreq, pools, msh, insertors_idle, 1);
					
				}
				
				if(GlobalParameters.ROUTING_POLICY.equals("MI") || GlobalParameters.ROUTING_POLICY.equals("PI")) {
					
					// The insertion functions:
					
						this.addSamplingFunctionsInsertion(driving_distances, pools, msh, insertors, 1);
					
					// The insertion functions for the idle workers:
					
						this.addSamplingFunctionsInsertion_idle(driving_distances_newreq, pools, msh, insertors_idle, 1);
					
				}
				
				if(!GlobalParameters.ROUTING_POLICY.equals("MI") && !GlobalParameters.ROUTING_POLICY.equals("MS") && !GlobalParameters.ROUTING_POLICY.equals("PI") && !GlobalParameters.ROUTING_POLICY.equals("PS")) {
					System.out.println("The user must select one of the available routing policies. MI, MS, PI, PS");
					System.out.println("Please check the configuration file");
					System.exit(0);
				}
			
			// 8. Stops the clock for the initialization time:
		
				if(GlobalParameters.PRINT_IN_CONSOLE) {
					System.out.println("\t\t\tEnd of the initialization step...");
				}
				
			// 9. Sets the pools:
				
				msh.setPools(pools);
				
			// 10. Sampling phase of MSH:
				
				if(GlobalParameters.PRINT_IN_CONSOLE) {
					System.out.println("\t\t\tStart of the sampling step...");
				}
				
				// Sampling phase:
				
				msh.run_sampling();
		
				
				if(GlobalParameters.PRINT_IN_CONSOLE) {
					System.out.println("\t\t\tEnd of the sampling step...");
				}
				
			// 11. Assembly phase:
				
				if(GlobalParameters.PRINT_IN_CONSOLE) {
					System.out.println("\t\t\tStart of the assembly step...");
				}
				
				msh.run_assembly();
				
				if(GlobalParameters.PRINT_IN_CONSOLE) {
					System.out.println("\t\t\tEnd of the assembly step...");
					System.out.println("\t\t\tAfter the assembler, the task was as accepted? "+assembler.task_was_accepted);
					System.out.println("\t\t\tCurrent solution:");
					for(Route route : assembler.initial_solution) {
						System.out.println("\t\t\t\t"+route);
					}
					if(assembler.task_was_accepted) {
						System.out.println("\t\t\tNew solution:");
						for(Route route : assembler.solution) {
							System.out.println("\t\t\t\t"+route);
						}
					}
					
				}
				
			// 12. If the task is accepted, we have to still make sure that this is actually a good idea!
				
				// We start by assuming that we will reject the task:
				
					boolean accept_task = false;
					last_values = "NA;NA";
				
				// If the task was accepted:
				
					if(assembler.task_was_accepted) { 
						
						// Greedy:
						
						accept_task = true;
						
						// Check if the user selected a rollout with a certain # of events:
						
							boolean skip_rollout = idleWorkerCanServe(notServed.get(notServed.size()-1));
							if(GlobalParameters.ROLLOUT_NUMBER_EVENTS > 0 && !skip_rollout && GlobalParameters.ACCEPTANCE_POLICY.equals("R")) {
								
								// Initialize counters to keep track of the benefits of accepting/rejecting the task:
								
									double reward_accepting = 0;
									double reward_rejecting = 0;
									
								// Create an array of full rollout tasks:
								
									RolloutTask[] rollouts = new RolloutTask[GlobalParameters.ROLLOUT_NUMBER_SCENARIOS];
								
								// Scenarios for the potential of the simulated routes:
									
									boolean uses_potential = GlobalParameters.ROUTING_POLICY.equals("PI") || GlobalParameters.ROUTING_POLICY.equals("PS");
									FutureRequests future_requests = uses_potential ? new FutureRequests(data,this.elapsed_time) : null;
									
								// Create a set of threads:
										
									Thread[] threads = new Thread[GlobalParameters.ROLLOUT_NUMBER_SCENARIOS];
									
								// Assign each rollout task in a thread:
									
									for(int scenario = 0; scenario < GlobalParameters.ROLLOUT_NUMBER_SCENARIOS; scenario++) {
										
										
										rollouts[scenario] = new RolloutTask(data,this.elapsed_time,scenario,this,assembler,future_requests);
			 							threads[scenario] = new Thread(rollouts[scenario]);
										
									}
									
									// Start the threads:
									
									for(int scenario = 0; scenario < GlobalParameters.ROLLOUT_NUMBER_SCENARIOS; scenario++) {
										
											threads[scenario].start();
											threads[scenario].join();
											
									}
								
								// Stop the threads:
									
									//for(int scenario = 0; scenario < GlobalParameters.ROLLOUT_NUMBER_SCENARIOS; scenario++) {
										
									//threads[scenario].join();
										
									//}
									
								// Compute the total expected reward of accepting or rejecting the task:
									
									for(int scenario = 0; scenario < GlobalParameters.ROLLOUT_NUMBER_SCENARIOS; scenario++) {
										reward_accepting+=rollouts[scenario].reward_accepting;
										reward_rejecting+=rollouts[scenario].reward_rejecting;
									}
										
								last_values = reward_accepting/GlobalParameters.ROLLOUT_NUMBER_SCENARIOS+";"+reward_rejecting/GlobalParameters.ROLLOUT_NUMBER_SCENARIOS;
								
							// Compare the two options: (Pick the best one!).
									
								if(reward_accepting < reward_rejecting - GlobalParameters.ROLLOUT_TRUST_THRESHOLD * GlobalParameters.ROLLOUT_NUMBER_SCENARIOS) {
									accept_task = false;
								}
								if(GlobalParameters.PRINT_IN_CONSOLE) {
									System.out.println("Accept: "+reward_accepting+" - Reject: "+reward_rejecting+" - "+accept_task+" - "+objective_function+" - "+event_id);	
								}
								
								// Print information for training a model:
								
								if(GlobalParameters.PRINT_INFO_FOR_MODEL) {
									
									// Print the information of the state:
									
									printStateInformationForModel(reward_accepting/GlobalParameters.ROLLOUT_NUMBER_SCENARIOS,reward_rejecting/GlobalParameters.ROLLOUT_NUMBER_SCENARIOS);
									
								}
								
							}
						
							
						// Check if the user selected to use the Multi knapsack evaluator:
							
							boolean skip_knapsack = idleWorkerCanServe(notServed.get(notServed.size()-1));
							if(GlobalParameters.ROLLOUT_NUMBER_EVENTS > 0 && !skip_knapsack && (GlobalParameters.ACCEPTANCE_POLICY.equals("MK") || GlobalParameters.ACCEPTANCE_POLICY.equals("MKI"))) {
								
								// Initialize counters to keep track of the benefits of accepting/rejecting the task:
									
									double reward_accepting = 0;
									double reward_rejecting = 0;
									
								// Create an array of evaluators tasks:
								
									EvaluatorTask[] evaluators = new EvaluatorTask[GlobalParameters.ROLLOUT_NUMBER_SCENARIOS];
								
								// Create an array of threads to store the evaluators:
								
									Thread[] threads = new Thread[GlobalParameters.ROLLOUT_NUMBER_SCENARIOS];
								
								// Assign each evaluator to a thread:
								
									for(int scenario = 0; scenario < GlobalParameters.ROLLOUT_NUMBER_SCENARIOS; scenario++) {
										
										
										evaluators[scenario] = new EvaluatorTask(data,this.elapsed_time,scenario,this,assembler);
			 							threads[scenario] = new Thread(evaluators[scenario]);
										
									}
								
								// Start the threads:
									
									for(int scenario = 0; scenario < GlobalParameters.ROLLOUT_NUMBER_SCENARIOS; scenario++) {
										
											threads[scenario].start();
											threads[scenario].join();
											
									}
								
								// Stop the threads:
									
									//for(int scenario = 0; scenario < GlobalParameters.ROLLOUT_NUMBER_SCENARIOS; scenario++) {
										
									//threads[scenario].join();
										
									//}
								
								// Compute the expected reward of both decisions:
									
									for(int scenario = 0; scenario < GlobalParameters.ROLLOUT_NUMBER_SCENARIOS; scenario++) {
										reward_accepting+=evaluators[scenario].reward_accepting;
										reward_rejecting+=evaluators[scenario].reward_rejecting;
									}
									
								last_values = reward_accepting/GlobalParameters.ROLLOUT_NUMBER_SCENARIOS+";"+reward_rejecting/GlobalParameters.ROLLOUT_NUMBER_SCENARIOS;
								
							// Compare the two options: (Pick the best one!).
									
								if(reward_accepting < reward_rejecting - GlobalParameters.ROLLOUT_TRUST_THRESHOLD * GlobalParameters.ROLLOUT_NUMBER_SCENARIOS) {
									accept_task = false;
								}
								if(GlobalParameters.PRINT_IN_CONSOLE) {
									System.out.println(event_id+" - Accept: "+reward_accepting+" - Reject: "+reward_rejecting+" - "+accept_task+" - "+event_id);	
								}
								//System.out.println(event_id+" - Accept: "+reward_accepting+" - Reject: "+reward_rejecting+" - "+accept_task+" - "+event_id);	
								
								
								// Print information for training a model:
								
								if(GlobalParameters.PRINT_INFO_FOR_MODEL) {
									
									// Print the information of the state:
									
										printStateInformationForModel(reward_accepting/GlobalParameters.ROLLOUT_NUMBER_SCENARIOS,reward_rejecting/GlobalParameters.ROLLOUT_NUMBER_SCENARIOS);
										
								}
							}
							
			
					}

			
					
				last_was_feasible = assembler.task_was_accepted;
				last_was_accepted = accept_task;
				
			// If the task is accepted:
				
				if(accept_task) {
					
					// 13. Store the current solution:
					
					routing_plan = new VRPSolution();
					for(Route route : assembler.solution) {
						route = computeRouteMetricsAtEachStepNew(route);
						routing_plan.addRoute(route);
					}
					
				// 14. Update the accepted and rejected tasks:
					
					for(Integer task : assembler.accepted) {
						this.was_accepted[task] = 1;
						objective_function+=1;
					}
					for(Integer task : assembler.rejected) {
						this.was_rejected[task] = 1;
						number_tasks_rejected+=1;
					}
					
				}else { //Keep the current routing plan and reject the task
					
					// 13. Store the current solution:
					
					routing_plan = new VRPSolution();
					for(Route route : assembler.initial_solution) {
						route = computeRouteMetricsAtEachStepNew(route);
						routing_plan.addRoute(route);
					}
					
				// 14. Update the accepted and rejected tasks:
					
					for(Integer task : assembler.accepted) {
						this.was_rejected[task] = 1;
					}
					for(Integer task : assembler.rejected) {
						this.was_rejected[task] = 1;
					}
					
				}
				
		
		if(GlobalParameters.PRINT_IN_CONSOLE) {
			System.out.println("\t\tFinished re-optimizing the current solution...");
		}
		
	}
	
	/**
	 * This method prints the features information associated with the current decision
	 */
	public void printStateInformationForML() {
		
		int current_original_id_request = data.events.get(event_id-1).getNode().id;
		GeographicCalculator euc = new GeographicCalculator();
		
		// Average - Minimum - Maximum # requests assigned to each worker
		
			double avg_stops = 0;
			double min_stops = Double.POSITIVE_INFINITY;
			double max_stops = 0;
			for(Route route : routing_plan.getRoutes()) {
		    	
		    	// Captures the stops, the arrival times and the parking status at each stop:
		    	
					@SuppressWarnings("unchecked")
					ArrayList<Integer> stops = (ArrayList<Integer>) route.getAttribute(RouteAttribute.STOPS);
					@SuppressWarnings("unchecked")
					ArrayList<Double>  arrival_times = (ArrayList<Double>) route.getAttribute(RouteAttribute.ARRIVAL_TIMES);
					int num_stops = 0;
					for(int i = 1 ; i < stops.size(); i++) {
			    		
			    		// If the arrival time to the current stop is larger than the current time:
			    		
			    		if(arrival_times.get(i) > this.elapsed_time) {
			    			
			    			num_stops++;
			    			
			    		}
			    		
					}
			    // Update the metrics:
			    	
					if(num_stops < min_stops) {
						min_stops = num_stops;
					}
					if(num_stops > max_stops) {
						max_stops = num_stops;
					}
					avg_stops += num_stops;
					
			    	
			}
			avg_stops = avg_stops / GlobalParameters.NUMBER_WORKERS;
			
		// Average - Minimum - Maximum # budget of each worker
		
			double avg_budget = 0;
			double min_budget = Double.POSITIVE_INFINITY;
			double max_budget = 0;
			for(int worker = 0 ; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
				if(workers_at_the_depot[worker] == 0) {
					double aux_budget = GlobalParameters.ROUTE_DURATION_LIMIT - arrival_times.get(worker);
					if(aux_budget < min_budget) {
						min_budget = aux_budget;
					}
					if(aux_budget > max_budget) {
						max_budget = aux_budget;
					}
					avg_budget += aux_budget;
				}else {
					double aux_budget = GlobalParameters.ROUTE_DURATION_LIMIT - elapsed_time;
					if(aux_budget < min_budget) {
						min_budget = aux_budget;
					}
					if(aux_budget > max_budget) {
						max_budget = aux_budget;
					}
					avg_budget += aux_budget;
				}
				
			}
			avg_budget = avg_budget / GlobalParameters.NUMBER_WORKERS;
			
		// Average - Minimum - Maximum distance to the requests in the current routes:
			
			double avg_distance_to_stops = 0;
			double min_distance_to_stops = Double.POSITIVE_INFINITY;
			double max_distance_to_stops = 0;
			int counter = 0;
			for(Route route : routing_plan.getRoutes()) {
		    	
		    	// Captures the stops, the arrival times and the parking status at each stop:
		    	
					@SuppressWarnings("unchecked")
					ArrayList<Integer> stops = (ArrayList<Integer>) route.getAttribute(RouteAttribute.STOPS);
					@SuppressWarnings("unchecked")
					ArrayList<Double>  arrival_times = (ArrayList<Double>) route.getAttribute(RouteAttribute.ARRIVAL_TIMES);
					
				// Iterate over the stops:
					
					for(int i = 1 ; i < stops.size(); i++) {
						
						int stop = stops.get(i);
						if(arrival_times.get(i) > this.elapsed_time) {
			    			
							double driving_time = euc.calc(data.nodes[stop].coor_x, data.nodes[stop].coor_y, data.nodes[current_original_id_request].coor_x, data.nodes[current_original_id_request].coor_y) * (1.0/parameters.GlobalParameters.DRIVING_SPEED) * 60;
							
							 // Update the metrics:
					    	
							if(driving_time < min_distance_to_stops) {
								min_distance_to_stops = driving_time;
							}
							if(driving_time > max_distance_to_stops) {
								max_distance_to_stops = driving_time;
							}
							avg_distance_to_stops += driving_time;
							
							counter++;
						}
					}
					
			   
					
			    	
			}
			avg_distance_to_stops = avg_distance_to_stops / counter;
			
			// Average - Minimum - Maximum distance to the requests in the current routes:
			
				double avg_distance_to_current_location = 0;
				double min_distance_to_current_location = Double.POSITIVE_INFINITY;
				double max_distance_to_current_location = 0;
				counter = 0;
				for(int worker = 0 ; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
					 	
					double driving_time = euc.calc(data.nodes[workers_destinations[worker]].coor_x, data.nodes[workers_destinations[worker]].coor_y, data.nodes[current_original_id_request].coor_x, data.nodes[current_original_id_request].coor_y);
					
					 // Update the metrics:
			    	
					if(driving_time < min_distance_to_current_location) {
						min_distance_to_current_location = driving_time;
					}
					if(driving_time > max_distance_to_current_location) {
						max_distance_to_current_location = driving_time;
					}
					avg_distance_to_current_location += driving_time;
					
					counter++;
   	
				}
				avg_distance_to_current_location = avg_distance_to_current_location / counter;
					
						
		// Elapsed time:
			
			double current_elapsed_time = this.elapsed_time;
			
		// # of free workers:
			
			int current_idle_workers = this.idle_workers;
			
		// # of revealed requests:
			
			int current_revealed_requests = this.number_tasks_revealed;
			
		// # of rejected requests:
			
			int current_rejected_requests = this.number_tasks_rejected;
			
			
		// About the request:
			
			double current_service_time_request = data.events.get(event_id-1).getNode().service;
		
		// Print the information to a txt file (without starting the file from scratch):
			
			try {
				PrintWriter pw = new PrintWriter(new FileWriter("./ml/data/currentRequest"+".txt",false));
				DecimalFormat df = new DecimalFormat("####0.00");
				String line = "";
				line+=current_service_time_request+",";
				line+=current_elapsed_time+",";
				line+=current_idle_workers+",";
				line+=current_revealed_requests+",";
				line+=current_rejected_requests+",";
				line+=objective_function+",";
				line+=df.format(min_distance_to_current_location)+",";
				line+=df.format(max_distance_to_current_location)+",";
				line+=df.format(avg_distance_to_current_location)+",";
				line+=df.format(min_distance_to_stops)+",";
				line+=df.format(max_distance_to_stops)+",";
				line+=df.format(avg_distance_to_stops)+",";
				line+=df.format(min_budget)+",";
				line+=df.format(max_budget)+",";
				line+=df.format(avg_budget)+",";
				line+=min_stops+",";
				line+=max_stops+",";
				line+=avg_stops+",";
				line+=0.0;
				pw.println(line);
				pw.close();
			}catch(Exception e) {
				System.out.println("Problem printing the current state for the ML model");
				e.printStackTrace();
				System.exit(0);
			}
			
			
	}
	
	/**
	 * This method prints the features information associated with the current decision
	 */
	public void printStateInformationForModel(double reward_accept, double reward_reject) {
		
		int current_original_id_request = data.events.get(event_id-1).getNode().id;
		GeographicCalculator euc = new GeographicCalculator();
		
		// Average - Minimum - Maximum # requests assigned to each worker
		
			double avg_stops = 0;
			double min_stops = Double.POSITIVE_INFINITY;
			double max_stops = 0;
			for(Route route : routing_plan.getRoutes()) {
		    	
		    	// Captures the stops, the arrival times and the parking status at each stop:
		    	
					@SuppressWarnings("unchecked")
					ArrayList<Integer> stops = (ArrayList<Integer>) route.getAttribute(RouteAttribute.STOPS);
					@SuppressWarnings("unchecked")
					ArrayList<Double>  arrival_times = (ArrayList<Double>) route.getAttribute(RouteAttribute.ARRIVAL_TIMES);
					int num_stops = 0;
					for(int i = 1 ; i < stops.size(); i++) {
			    		
			    		// If the arrival time to the current stop is larger than the current time:
			    		
			    		if(arrival_times.get(i) > this.elapsed_time) {
			    			
			    			num_stops++;
			    			
			    		}
			    		
					}
			    // Update the metrics:
			    	
					if(num_stops < min_stops) {
						min_stops = num_stops;
					}
					if(num_stops > max_stops) {
						max_stops = num_stops;
					}
					avg_stops += num_stops;
					
			    	
			}
			avg_stops = avg_stops / GlobalParameters.NUMBER_WORKERS;
			
		// Average - Minimum - Maximum # budget of each worker
		
			double avg_budget = 0;
			double min_budget = Double.POSITIVE_INFINITY;
			double max_budget = 0;
			for(int worker = 0 ; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
				if(workers_at_the_depot[worker] == 0) {
					double aux_budget = GlobalParameters.ROUTE_DURATION_LIMIT - arrival_times.get(worker);
					if(aux_budget < min_budget) {
						min_budget = aux_budget;
					}
					if(aux_budget > max_budget) {
						max_budget = aux_budget;
					}
					avg_budget += aux_budget;
				}else {
					double aux_budget = GlobalParameters.ROUTE_DURATION_LIMIT - elapsed_time;
					if(aux_budget < min_budget) {
						min_budget = aux_budget;
					}
					if(aux_budget > max_budget) {
						max_budget = aux_budget;
					}
					avg_budget += aux_budget;
				}
				
			}
			avg_budget = avg_budget / GlobalParameters.NUMBER_WORKERS;
			
		// Average - Minimum - Maximum distance to the requests in the current routes:
			
			double avg_distance_to_stops = 0;
			double min_distance_to_stops = Double.POSITIVE_INFINITY;
			double max_distance_to_stops = 0;
			int counter = 0;
			for(Route route : routing_plan.getRoutes()) {
		    	
		    	// Captures the stops, the arrival times and the parking status at each stop:
		    	
					@SuppressWarnings("unchecked")
					ArrayList<Integer> stops = (ArrayList<Integer>) route.getAttribute(RouteAttribute.STOPS);
					@SuppressWarnings("unchecked")
					ArrayList<Double>  arrival_times = (ArrayList<Double>) route.getAttribute(RouteAttribute.ARRIVAL_TIMES);
					
				// Iterate over the stops:
					
					for(int i = 1 ; i < stops.size(); i++) {
						
						int stop = stops.get(i);
						if(arrival_times.get(i) > this.elapsed_time) {
			    			
							double driving_time = euc.calc(data.nodes[stop].coor_x, data.nodes[stop].coor_y, data.nodes[current_original_id_request].coor_x, data.nodes[current_original_id_request].coor_y) * (1.0/parameters.GlobalParameters.DRIVING_SPEED) * 60;
							
							 // Update the metrics:
					    	
							if(driving_time < min_distance_to_stops) {
								min_distance_to_stops = driving_time;
							}
							if(driving_time > max_distance_to_stops) {
								max_distance_to_stops = driving_time;
							}
							avg_distance_to_stops += driving_time;
							
							counter++;
						}
					}
					
			   
					
			    	
			}
			avg_distance_to_stops = avg_distance_to_stops / counter;
			
			// Average - Minimum - Maximum distance to the requests in the current routes:
			
				double avg_distance_to_current_location = 0;
				double min_distance_to_current_location = Double.POSITIVE_INFINITY;
				double max_distance_to_current_location = 0;
				counter = 0;
				for(int worker = 0 ; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
					 	
					double driving_time = euc.calc(data.nodes[workers_destinations[worker]].coor_x, data.nodes[workers_destinations[worker]].coor_y, data.nodes[current_original_id_request].coor_x, data.nodes[current_original_id_request].coor_y);
					
					 // Update the metrics:
			    	
					if(driving_time < min_distance_to_current_location) {
						min_distance_to_current_location = driving_time;
					}
					if(driving_time > max_distance_to_current_location) {
						max_distance_to_current_location = driving_time;
					}
					avg_distance_to_current_location += driving_time;
					
					counter++;
   	
				}
				avg_distance_to_current_location = avg_distance_to_current_location / counter;
					
						
		// Elapsed time:
			
			double current_elapsed_time = this.elapsed_time;
			
		// # of free workers:
			
			int current_idle_workers = this.idle_workers;
			
		// # of revealed requests:
			
			int current_revealed_requests = this.number_tasks_revealed;
			
		// # of rejected requests:
			
			int current_rejected_requests = this.number_tasks_rejected;
			
			
		// About the request:
			
			int current_event_id = event_id-1;
			int current_id_request = data.events.get(event_id-1).getNode().id;
			double current_service_time_request = data.events.get(event_id-1).getNode().service;
			double current_coorx_request = data.events.get(event_id-1).getNode().coor_x;
			double current_coory_request = data.events.get(event_id-1).getNode().coor_y;
			
			
		// Print the information to a txt file (without starting the file from scratch):
			
			try {
				PrintWriter pw = new PrintWriter(new FileWriter("./ml/auxiliar/features"+".txt",true));
				DecimalFormat df = new DecimalFormat("####0.00");
				String line = "";
				line+=data.getData_file()+",";
				line+=GlobalParameters.POLICY_NAME+",";
				line+=current_event_id+",";
				line+=current_id_request+",";
				line+=current_service_time_request+",";
				line+=current_coorx_request+",";
				line+=current_coory_request+",";
				line+=current_elapsed_time+",";
				line+=current_idle_workers+",";
				line+=current_revealed_requests+",";
				line+=current_rejected_requests+",";
				line+=objective_function+",";
				line+=df.format(min_distance_to_current_location)+",";
				line+=df.format(max_distance_to_current_location)+",";
				line+=df.format(avg_distance_to_current_location)+",";
				line+=df.format(min_distance_to_stops)+",";
				line+=df.format(max_distance_to_stops)+",";
				line+=df.format(avg_distance_to_stops)+",";
				line+=df.format(min_budget)+",";
				line+=df.format(max_budget)+",";
				line+=df.format(avg_budget)+",";
				line+=min_stops+",";
				line+=max_stops+",";
				line+=avg_stops+",";
				line+=reward_accept+",";
				line+=reward_reject;
				pw.println(line);
				pw.close();
			}catch(Exception e) {
				System.out.println("Problem printing the current state");
				e.printStackTrace();
				System.exit(0);
			}
			
			
	}
	
	public void printTargetInformationForModel() {
		
		// Print the information to a txt file (without starting the file from scratch):
		
					try {
						PrintWriter pw = new PrintWriter(new FileWriter("./ml/auxiliar/target"+".txt",true));
						//DecimalFormat df = new DecimalFormat("####0.00");
						String line = "";
						line+=data.getData_file()+",";
						line+=GlobalParameters.POLICY_NAME+",";
						line+=event_id-1+",";
						line+=this.objective_function;
						pw.println(line);
						pw.close();
					}catch(Exception e) {
						System.out.println("Problem printing the current state");
						e.printStackTrace();
						System.exit(0);
					}
	}
	
	
	/**
	 * This method builds the initial solution that only serves the scheduled tasks.
	 * With this goal in mind we use the MSH matheuristic.
	 * 
	 * @throws IOException
	 */
	public void buildInitialSolution() throws IOException {
		
		if(GlobalParameters.PRINT_IN_CONSOLE) {
			System.out.println("\tStarting to build the initial solution...");
		}
		double max_walking_distance = GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT;
		int num_max_pool = GlobalParameters.MSH_MAX_POOL_SIZE;
		int num_iterations_msh = GlobalParameters.MSH_NUM_ITERATIONS;
		
		// Main logic for the MSH !	
		
			// 1. Distance matrices:
			
				// Depot to customers driving distance matrix
				
					ArrayDistanceMatrix driving_distances = null;
					driving_distances = new DepotToScheduledDrivingDistanceMatrix(data);
					
				// Depot to customers driving distance matrix
					
					ArrayDistanceMatrix walking_distances = null;
					walking_distances = new DepotToScheduledWalkingDistancesMatrix(data);
	
				// Depot to customers driving times matrix
					
					ArrayDistanceMatrix driving_times = null;
					driving_times = new DepotToScheduledDrivingTimesMatrix(data);
					
				// Depot to customers walking times matrix
					
					ArrayDistanceMatrix walking_times = null;
					walking_times = new DepotToScheduledWalkingTimesMatrix(data);
					
			// 2. Initializes an array to store all the route pools. We will have one pool for each satellite/tspHeuristic
						
				ArrayList<RoutePool> pools = new ArrayList<RoutePool>();			
					
			// 3. Creates an assembler:
				
				AssemblyFunction assembler = null;
				
				if(GlobalParameters.OFFLINE_POLICY.equals("M")) {
					assembler = new InitialSolutionMyopicAssembler(this.grb_env,data.number_scheduled,true);//GUROBI
				}
				
				if(GlobalParameters.OFFLINE_POLICY.equals("P") || GlobalParameters.OFFLINE_POLICY.equals("PS")) {
					assembler = new InitialSolutionPotentialBasedAssembler(this.grb_env,data.number_scheduled,true,data,this::computeRouteMetrics);//GUROBI
					GlobalParameters.MSH_MAX_POOL_SIZE = 1000;
					//GlobalParameters.MSH_NUM_ITERATIONS = 5;
				}
				
			// 4. Initializes the MSH object with the assembler and the # of threads:
				
				MSH msh = new MSH(assembler,GlobalParameters.THREADS);	
				
			// 5. Initializes the split algorithm: 
				
				Split split = null;
				if(GlobalParameters.OFFLINE_POLICY.equals("M")) {
					split = new SplitPLRP(driving_distances,driving_times,walking_distances,walking_times,data);	
				}
				if(GlobalParameters.OFFLINE_POLICY.equals("P") || GlobalParameters.OFFLINE_POLICY.equals("PS")) {
					split = new SplitPLRPAll(driving_distances,driving_times,walking_distances,walking_times,data);	
				}
			// 6. Number of iterations for each TSP heuristc:
				
				int num_iterations = (int) Math.ceil(GlobalParameters.MSH_NUM_ITERATIONS/8);
				if(num_iterations < 1) {
					num_iterations = 1;
				}
				
			// 7. Set-up of the sampling functions: 
				
				// With a high level of randomization:
					
					this.addSamplingFunctionsHighSE(driving_distances,pools,msh,split,num_iterations);
					
						
				// With a low level of randomization:
					
					this.addSamplingFunctionsLowSE(driving_distances,pools,msh,split,num_iterations);
							
			// 8. Stops the clock for the initialization time:
	
				if(GlobalParameters.PRINT_IN_CONSOLE) {
					System.out.println("\t\tEnd of the initialization step...");
				}
				
			// 9. Sets the pools:
				
				msh.setPools(pools);
				
			// 10. Sampling phase of MSH:
				
				if(GlobalParameters.PRINT_IN_CONSOLE) {
					System.out.println("\t\tStart of the sampling step...");
				}
				
				// Sampling phase:
				
				msh.run_sampling();
		
				
				if(GlobalParameters.PRINT_IN_CONSOLE) {
					System.out.println("\t\tEnd of the sampling step...");
				}
				
			// 11. Assembly phase:
				
				if(GlobalParameters.PRINT_IN_CONSOLE) {
					System.out.println("\t\tStart of the assembly step...");
				}
				
				msh.run_assembly();
				
				if(GlobalParameters.PRINT_IN_CONSOLE) {
					System.out.println("\t\tEnd of the assembly step...");
				}
				
			// 12. Store the current solution:
				
				routing_plan = new VRPSolution();
				int counter = 0;
				for(Route route : assembler.solution) {
					route = computeRouteMetricsAtEachStep(route);
					route.setAttribute(RouteAttribute.WORKER_ID, counter);
					counter++;
					routing_plan.addRoute(route);	
					if(GlobalParameters.PRINT_IN_CONSOLE) {
						System.out.println("\t\tInitial solution. Stops: "+route.getAttribute(RouteAttribute.STOPS).toString()+" Arrival times: "+route.getAttribute(RouteAttribute.ARRIVAL_TIMES).toString()+" Worker  ID: "+route.getAttribute(RouteAttribute.WORKER_ID));
					}
					// Print the initial plans for plotting. 
					printInitialRoutingPlanForPlotting();
					
				}
				
				//this.routing_plan = assembler.solution;
		
		GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT = max_walking_distance;
		GlobalParameters.MSH_MAX_POOL_SIZE = num_max_pool;
		GlobalParameters.MSH_NUM_ITERATIONS = num_iterations_msh;
		
		if(GlobalParameters.PRINT_IN_CONSOLE) {
			System.out.println("\tFinished building the initial solution...");
		}		
		
	}
	
	public void printInitialRoutingPlanForPlotting() throws FileNotFoundException {
		
		// Store the name of the folder:
		
	    String directoryName = GlobalParameters.RESULT_FOLDER+data.getData_file();
	    directoryName = directoryName.replace(".txt", "");
	
	// Checks if the folder exists:
	    
	    File directory = new File(directoryName);
	    if (! directory.exists()){
	        directory.mkdir();
	    }
	    
	 // If the routing plan is not empty:
	    
	    if(routing_plan.getRoutes().size() > 0 ) {
	    	
	    	// Creates a new print writer:
		    
		    	PrintWriter pw = new PrintWriter(new File(directoryName+"/InitialPlan"+".txt"));
		
		    // Iterates over the routes in the routing plan:
		    
			    for(Route route : routing_plan.getRoutes()) {
			    	
			    	// Captures the stops, the arrival times and the parking status at each stop:
			    	
						@SuppressWarnings("unchecked")
						ArrayList<Integer> stops = (ArrayList<Integer>) route.getAttribute(RouteAttribute.STOPS);
				    	@SuppressWarnings("unchecked")
						ArrayList<Double>  arrival_times = (ArrayList<Double>) route.getAttribute(RouteAttribute.ARRIVAL_TIMES);
				    	@SuppressWarnings("unchecked")
						ArrayList<Integer> parking_sit = (ArrayList<Integer>) route.getAttribute(RouteAttribute.PARKING_SPOTS);
						
			    	// Retrieves the worker id:
			    	
			    		int worker = (int)route.getAttribute(RouteAttribute.WORKER_ID);
			    	
			    	// Initializes the current parking spot and the parking status:
			    	
						int parking_spot = -1;
						boolean returned_to_parking = false;
						
					// Iterates over the stops in the route:
					
				    	for(int i = 1 ; i < stops.size(); i++) {
				    		
				    		// If the arrival time to the current stop is larger than the current time:
				    		
				    		if(arrival_times.get(i) > this.elapsed_time) {
				    			
				    			// Check if the car is parked:
				    			
				    			if(parking_sit.get(i) == -1 && !returned_to_parking) {
				    				pw.println((stops.get(i-1)+1)+";"+(stops.get(i)+1)+";"+1+";"+worker); // Print a driving arc
				    			}else {
				    				pw.println((stops.get(i-1)+1)+";"+(stops.get(i)+1)+";"+2+";"+worker); // Print a walking arc
				    				if(stops.get(i) == parking_spot) {
				    					returned_to_parking = false;
				    					parking_spot = -1;
				    				}else {
				    					if(parking_spot == -1) {
				    						parking_spot = stops.get(i-1);
				    					}
				    					returned_to_parking = true;
				    				}
				    				
				    			}
				    			
				    			
				    		}
				    		
				    	}
			    	
			    }
			    
			// Closes the print writer
			    
			    pw.close();
			    
	    }
		
		
	}
	
	/**
	 * Stores the trips of a route that leave before a given time and were not stored yet
	 */
	@SuppressWarnings("unchecked")
	private void recordTrips(Route route, double until) {
		
		int worker = (int) route.getAttribute(RouteAttribute.WORKER_ID);
		ArrayList<Integer> stops = (ArrayList<Integer>) route.getAttribute(RouteAttribute.STOPS);
		ArrayList<Double> times = (ArrayList<Double>) route.getAttribute(RouteAttribute.ARRIVAL_TIMES);
		ArrayList<Integer> parking = (ArrayList<Integer>) route.getAttribute(RouteAttribute.PARKING_SPOTS);
		
		for(int i = 0; i < stops.size()-1; i++) {
			// The walk back to the car can take no time, if the request is at the parking stop:
			boolean ends_walk = parking.get(i) != -1 && times.get(i+1) <= until;
			if(times.get(i) >= until && !ends_walk) {
				break;
			}
			if(times.get(i) >= workers_last_trip[worker] - GlobalParameters.DECIMAL_PRECISION && !stops.get(i).equals(stops.get(i+1))) {
				int mode = parking.get(i) == -1 && parking.get(i+1) == -1 ? 1:2; //1: driving, 2: walking
				String trip = worker+";"+(stops.get(i)+1)+";"+(stops.get(i+1)+1)+";"+mode+";"+times.get(i)+";"+times.get(i+1);
				// A walk of 0 minutes stays in the route after it is recorded:
				if(times.get(i).equals(times.get(i+1)) && trips.contains(trip)) {
					continue;
				}
				trips.add(trip);
				workers_last_trip[worker] = times.get(i+1);
			}
		}
	}
	
	/**
	 * For each route in the current route plan, compute what would be the next location 
	 * and the time in which it will be available for re-routing!.
	 * 
	 */
	@SuppressWarnings("unchecked")
	public void computeCurrentLocationsNew() {
		
		if(GlobalParameters.PRINT_IN_CONSOLE) {
			System.out.println("\t\tAdjusting locations...");	
		}
		
		// Create a new routing plan:
		
			VRPSolution new_routing_plan = new VRPSolution();
		
		// Counter on the number of workers:
			
			int currentWorker = 0;
			
		// Iterate over all the routes in the route plan:
		
			for(Route route : routing_plan.getRoutes()) {
				
				if(GlobalParameters.PRINT_IN_CONSOLE) {
					System.out.println("\t\t\tEvaluating route: "+route+" at "+this.elapsed_time);
				}
				
				// Store the current reward of the route:
				
					int reward = (int)route.getAttribute(RouteAttribute.REWARD);
				
				// Recover the id of the worker:
				
					currentWorker = (int)route.getAttribute(RouteAttribute.WORKER_ID);
				
				// For each route iterate over the "proposed arrival times" 
				
					ArrayList<Double> arrivals = (ArrayList<Double>)route.getAttribute(RouteAttribute.ARRIVAL_TIMES);
					ArrayList<Integer> stops = (ArrayList<Integer>) route.getAttribute(RouteAttribute.STOPS);
					ArrayList<Integer> parking_stops = (ArrayList<Integer>) route.getAttribute(RouteAttribute.PARKING_SPOTS);
					ArrayList<Double> walks_dists = (ArrayList<Double>) route.getAttribute(RouteAttribute.ARRIVAL_WALK_DISTS);
					
				// If the elapsed time is less than the first arrival: it means the actual location should be the first stop
					
					if(this.elapsed_time < arrivals.get(0)) {
						route.setAttribute(RouteAttribute.ACTUAL_TIME, arrivals.get(0));
						route.setAttribute(RouteAttribute.ACTUAL_LOCATION, stops.get(0));
						route.setAttribute(RouteAttribute.ACTUAL_WALK_DISTANCE, walks_dists.get(0));
						
						if(stops.get(0) > data.number_scheduled && was_served[stops.get(0)] == 0) {
							reward--;
						}
						if(was_served[stops.get(0)] == 0 && stops.get(0) != 0) {
							actual_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).add(stops.get(0));
							status_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).add(parking_stops.get(0));
							
						}
						was_served[stops.get(0)] = 1;
						
						
					}
					
				// If the elapsed time is higher than the last arrival: it means the route is finished	
				
					if(this.elapsed_time > arrivals.get(arrivals.size()-1)) {
						
						for(int i = 0; i < arrivals.size()-1;i++) {
							if(stops.get(i) > data.number_scheduled && was_served[stops.get(i)] == 0) {
								reward--;
							}
							if(route.getAttribute(RouteAttribute.ACTUAL_TIME) != null) {
								if(stops.get(i) != 0 && (Double)route.getAttribute(RouteAttribute.ACTUAL_TIME) < arrivals.get(i)) { //was_served[stops.get(i)] == 0 && 
									actual_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).add(stops.get(i));
									status_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).add(parking_stops.get(i));
								}
							}
							if(route.getAttribute(RouteAttribute.ACTUAL_TIME) == null) {
								if(stops.get(i) != 0 && i > 0) {
									actual_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).add(stops.get(i));
									status_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).add(parking_stops.get(i));
								}
							}
							
							was_served[stops.get(i)] = 1;
							
							
						}
						route.setAttribute(RouteAttribute.ACTUAL_TIME, arrivals.get(arrivals.size()-1));
						route.setAttribute(RouteAttribute.ACTUAL_LOCATION, stops.get(arrivals.size()-1));
						route.setAttribute(RouteAttribute.ACTUAL_WALK_DISTANCE, walks_dists.get(arrivals.size()-1));
						
						actual_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).add(stops.get(arrivals.size()-1));
						status_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).add(-1);
					}
				
				// If the elapsed time is sometime in between:
				
					boolean found = false;
					for(int i = 0 ; i < arrivals.size()-1 && !found; i++) {
						
						if(this.elapsed_time >= arrivals.get(i) && this.elapsed_time <= arrivals.get(i+1)) {
							
							found = true;
							if(parking_stops.get(i+1) != -1) { //We parked the car 
								boolean comeback = false;
								for(int j = i+1 ; j < arrivals.size()-1 && !comeback; j++) {
									if(parking_stops.get(j) == -1) {
										comeback = true;
										route.setAttribute(RouteAttribute.ACTUAL_TIME, arrivals.get(j));
										route.setAttribute(RouteAttribute.ACTUAL_LOCATION, stops.get(j));
										route.setAttribute(RouteAttribute.ACTUAL_WALK_DISTANCE, walks_dists.get(j));
										if(!actual_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).get(actual_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).size()-1).equals(stops.get(j))) {
											actual_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).add(stops.get(j));
											status_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).add(parking_stops.get(j));
										}
										
									}else {
										if(stops.get(j) > data.number_scheduled && was_served[stops.get(j)] == 0) {
											reward--;
										}
										if(was_served[stops.get(j)] == 0 && stops.get(j) != 0) {
											actual_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).add(stops.get(j));
											status_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).add(parking_stops.get(j));
										}
										
										was_served[stops.get(j)] = 1;
										
									}
								}
							}else { //We did not parked the car
								
								route.setAttribute(RouteAttribute.ACTUAL_TIME, arrivals.get(i+1));
								route.setAttribute(RouteAttribute.ACTUAL_LOCATION, stops.get(i+1));
								route.setAttribute(RouteAttribute.ACTUAL_WALK_DISTANCE, walks_dists.get(i+1));
								if(stops.get(i+1) > data.number_scheduled && was_served[stops.get(i+1)] == 0) {
									reward--;
								}
								
								if(!actual_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).get(actual_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).size()-1).equals(stops.get(i+1))) {
									actual_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).add(stops.get(i+1));
									status_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).add(parking_stops.get(i+1));		
								}
								
								was_served[stops.get(i+1)] = 1;
								
							}
							
						}else if(this.elapsed_time > arrivals.get(i) && arrivals.get(i+1) <= this.elapsed_time ){
							
							if(stops.get(i+1) > data.number_scheduled && was_served[stops.get(i+1)] == 0) {
								reward--;
							}
							
							if(was_served[stops.get(i+1)] == 0 && stops.get(i+1) != 0) {
								actual_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).add(stops.get(i+1));
								status_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).add(parking_stops.get(i+1));
								if(parking_stops.get(i+1) != -1 && parking_stops.get(i+2) == -1) { 
									actual_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).add(stops.get(i+2));
									status_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).add(parking_stops.get(i+2));
								}
							}
							
							
							
							was_served[stops.get(i+1)] = 1;
							
						}
						
					}
				
				// Store the new reward:
					
					route.setAttribute(RouteAttribute.REWARD, reward);
					route.setAttribute(RouteAttribute.CREATED_BY,"ComputeNewLocations");
					
				// Add the route to the routing plan:
				
					new_routing_plan.addRoute(route);
				
					if(GlobalParameters.PRINT_IN_CONSOLE) {
						System.out.println("\t\t\tCurrent information. Stops: "+stops.toString()+" Arrival Times: "+arrivals.toString()+" Worker ID: "+currentWorker+" Actual location: "+route.getAttribute(RouteAttribute.ACTUAL_LOCATION)+" Actual time: "+route.getAttribute(RouteAttribute.ACTUAL_TIME)+" - Parking status: "+parking_stops.toString()+" - Walking distance: "+route.getAttribute(RouteAttribute.ACTUAL_WALK_DISTANCE));
						
					}
					
				// Store the trips that can no longer change:
					
					recordTrips(route, (double)route.getAttribute(RouteAttribute.ACTUAL_TIME));
					
				// Adjust the waiting times at the depot:
					
					if(workers_destinations[currentWorker] == 0 && (int)route.getAttribute(RouteAttribute.ACTUAL_LOCATION) > 0) {
						waiting_times_at_depot.put(currentWorker, waiting_times_at_depot.get(currentWorker) + ((double)route.getAttribute(RouteAttribute.START_TIME) - workers_last_arrival_the_depot[currentWorker]));
					}
					
				// Store the information of the worker for easy access:
					
					workers_destinations[currentWorker] = (int)route.getAttribute(RouteAttribute.ACTUAL_LOCATION);
					workers_arrival_times_destinations[currentWorker] = (double)route.getAttribute(RouteAttribute.ACTUAL_TIME);
					workers_available_walk_distance[currentWorker] = (double)route.getAttribute(RouteAttribute.ACTUAL_WALK_DISTANCE);
					arrival_times.put(currentWorker, (double)route.getAttribute(RouteAttribute.DURATION));
				
				// If the worker is departing from the the depot, store the current time:
					
					if(workers_departed_from_depot[currentWorker] == 0)
					{
						departure_times.put(currentWorker, (double)route.getAttribute(RouteAttribute.START_TIME));
						
					}		

				// Update the workers location:
					
					workers_departed_from_depot[currentWorker] = 1;
					if(workers_destinations[currentWorker] == 0) {
						workers_returned_to_depot[currentWorker] = 1;
						workers_last_arrival_the_depot[currentWorker] = workers_arrival_times_destinations[currentWorker];
						arrival_times.put(currentWorker,workers_arrival_times_destinations[currentWorker]);
					}
					
				// Update the worker counter:
					
					currentWorker++;
				
			}
			
		// Update the location of the workers that are idle:
			
			idle_workers = 0;
			for(int i = 0; i < GlobalParameters.NUMBER_WORKERS; i++) {
				
				if(workers_departed_from_depot[i] == 0) {
					workers_destinations[i] = 0;
					workers_arrival_times_destinations[i] = this.elapsed_time;
					workers_available_walk_distance[i] = 0.0;
					idle_workers ++;
				}
				
				if(workers_destinations[i] == 0) {
					workers_at_the_depot[i] = 1;
					
					workers_arrival_times_destinations[i] = this.elapsed_time;
				}else {
					workers_at_the_depot[i] = 0;
					
				}
				
			}
			
			if(GlobalParameters.PRINT_IN_CONSOLE) {
				System.out.println("\t\t\tCurrent information. Workers departed: "+Arrays.toString(workers_departed_from_depot)+" Workers returned: "+Arrays.toString(workers_returned_to_depot)+" - Workers at depot: "+Arrays.toString(workers_at_the_depot)+" - Workers destinations: "+Arrays.toString(workers_destinations));
			}
			
		// Update the routing plan:
	
			routing_plan = new_routing_plan;
		
	}
	
	/**
	 * For each route in the current route plan, compute what would be the next location 
	 * and the time in which it will be available for re-routing!.
	 * 
	 */
	@SuppressWarnings("unchecked")
	public void computeCurrentLocations() {
		
		// Create a new routing plan:
		
			VRPSolution new_routing_plan = new VRPSolution();
		
		// Counter on the number of workers:
			
			int currentWorker = 0;
			
		// Iterate over all the routes in the route plan:
		
			for(Route route : routing_plan.getRoutes()) {
				
				
				// For each route iterate over the "proposed arrival times" 
				
				ArrayList<Double> arrivals = (ArrayList<Double>)route.getAttribute(RouteAttribute.ARRIVAL_TIMES);
				ArrayList<Integer> stops = (ArrayList<Integer>) route.getAttribute(RouteAttribute.STOPS);
				ArrayList<Integer> parking_stops = (ArrayList<Integer>) route.getAttribute(RouteAttribute.PARKING_SPOTS);
				ArrayList<Double> walks_dists = (ArrayList<Double>) route.getAttribute(RouteAttribute.ARRIVAL_WALK_DISTS);
				
				boolean found = false;
				for(int i = 0 ; i < arrivals.size()-1 && !found; i++) {
					
					if(this.elapsed_time > arrivals.get(i) && this.elapsed_time <= arrivals.get(i+1)) {
						
						found = true;
						if(parking_stops.get(i+1) != -1) {
							boolean comeback = false;
							for(int j = i+1 ; j < arrivals.size()-1 && !comeback; j++) {
								if(parking_stops.get(j) == -1) {
									comeback = true;
									route.setAttribute(RouteAttribute.ACTUAL_TIME, arrivals.get(j));
									route.setAttribute(RouteAttribute.ACTUAL_LOCATION, stops.get(j));
									route.setAttribute(RouteAttribute.ACTUAL_WALK_DISTANCE, walks_dists.get(j));
								}else {
									was_served[stops.get(j)] = 1;
									actual_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).add(stops.get(j));
									
								}
							}
						}else {
							route.setAttribute(RouteAttribute.ACTUAL_TIME, arrivals.get(i+1));
							route.setAttribute(RouteAttribute.ACTUAL_LOCATION, stops.get(i+1));
							route.setAttribute(RouteAttribute.ACTUAL_WALK_DISTANCE, walks_dists.get(i+1));
							was_served[stops.get(i+1)] = 1;
							actual_routes.get(route.getAttribute(RouteAttribute.WORKER_ID)).add(stops.get(i+1));
							
						}
						
					}
					
				}
					route.setAttribute(RouteAttribute.CREATED_BY,"ComputeNewLocationsOld");
				
				
				// Add the route to the routing plan:
				
					new_routing_plan.addRoute(route);
				
				// Store the information of the worker for easy access:
					
					workers_destinations[currentWorker] = (int)route.getAttribute(RouteAttribute.ACTUAL_LOCATION);
					workers_arrival_times_destinations[currentWorker] = (double)route.getAttribute(RouteAttribute.ACTUAL_TIME);
					workers_available_walk_distance[currentWorker] = (double)route.getAttribute(RouteAttribute.ACTUAL_WALK_DISTANCE);
					
					if(workers_destinations[currentWorker] != 0) {
						workers_at_the_depot[currentWorker] = 0;
						workers_departed_from_depot[currentWorker] = 1;
					}
					if(workers_destinations[currentWorker] == 0) {
						workers_returned_to_depot[currentWorker] = 1;
					}
				
				// Update the worker counter:
					
					currentWorker++;
				
			}
			
		// Update the location of the workers that are idle:
			
			idle_workers = 0;
			for(int i = currentWorker; i < GlobalParameters.NUMBER_WORKERS; i++) {
				
				workers_destinations[i] = 0;
				workers_at_the_depot[i] = 1;
				workers_arrival_times_destinations[i] = this.elapsed_time;
				workers_available_walk_distance[i] = 0.0;
				idle_workers ++;
			}
			
		// Update the routing plan:
	
			routing_plan = new_routing_plan;
		
	}
	
	/**
	 * This method computes key metrics to each stop in a route
	 * @param r
	 */
	public Route computeRouteMetricsAtEachStep(Route r) {
		
		// Get the route chain a more friendly format:
		
			String chain = convertChainToFormat(r);
			r.setAttribute(RouteAttribute.CHAIN_FORMAT, chain);
			
		// Compute key metrics: 
			
			// Initialize the metrics:
			
				double current_time = 0.0;
				double current_walk_dis = 0.0;
				double current_time_subtour = 0.0;
				int current_park_spot = -1;
				
			// Initializes arrays to store the stops, the arrival times, the parking spots..
				
				ArrayList<Integer> stops = new ArrayList<Integer>();
				ArrayList<Double> arrival_times = new ArrayList<Double>();
				ArrayList<Integer> arrival_parking_spots = new ArrayList<Integer>();
				ArrayList<Double> arrival_walk_dists = new ArrayList<Double>();
				ArrayList<Double> arrival_time_subtour = new ArrayList<Double>();
				 
			// Iterate over the arcs in the route:
				
				String[] route_parts = chain.split(";");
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
	 * This method computes key metrics to each stop in a route
	 * @param r
	 */
	@SuppressWarnings("unchecked")
	public Route computeRouteMetricsAtEachStepNew(Route r) {
		
		computeRouteMetrics(r);
		ArrayList<Double> times = (ArrayList<Double>) r.getAttribute(RouteAttribute.ARRIVAL_TIMES);
		ArrayList<Double> walked = (ArrayList<Double>) r.getAttribute(RouteAttribute.ARRIVAL_WALK_DISTS);
		
		if(times.get(times.size()-1) > GlobalParameters.ROUTE_DURATION_LIMIT + Math.pow(10,-GlobalParameters.PRECISION)) {
			System.out.println("Error, a route with a total duration larger than the limit"+" - "+times.get(times.size()-1));
			System.out.println(r.getAttribute(RouteAttribute.CHAIN_FORMAT));
			System.out.println(r.getAttribute(RouteAttribute.CREATED_BY));
			System.exit(0);
		}
		if(walked.get(walked.size()-1) > GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT + Math.pow(10,-GlobalParameters.PRECISION)) {
			System.out.println("Error, a route with a total walking distance larger than the limit" +" - "+walked.get(walked.size()-1));
			System.exit(0);
		}
		return r;
	}
	
	/**
	 * This method computes key metrics to each stop in a route, without checking the limits
	 * @param r
	 */
	public Route computeRouteMetrics(Route r) {
		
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
	 * This methods adds the sampling functions with a high level of randomization selected by the user
	 * @param data
	 * @param distances_satellite_customers
	 * @param pools
	 * @param msh
	 * @param splits
	 * @param num_iterations
	 * @return
	 */
	public void addSamplingFunctionsHighSE(ArrayDistanceMatrix distances,ArrayList<RoutePool> pools,MSH msh, Split split,int num_iterations) {

		// Sets the seed for the generation of random numbers:
		
			Random random_nn = new Random(GlobalParameters.SEED+90+1000);
			Random random_ni = new Random(GlobalParameters.SEED+100+1000);
			Random random_fi = new Random(GlobalParameters.SEED+110+1000);
			Random random_bi = new Random(GlobalParameters.SEED+120+1000);
			
		// Initializes the tsp heuristics:
		
				// RNN:
				
				NNHeuristic nn = new NNHeuristic(distances);
				nn.setRandomized(true);
				nn.setRandomGen(random_nn);
				nn.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_HIGH_RN);
				nn.setInitNode(0);
				
				
			// RNI:
				
				InsertionHeuristic ni = new InsertionHeuristic(distances,"NEAREST_INSERTION");
				ni.setRandomized(true);
				ni.setRandomGen(random_ni);
				ni.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_HIGH);
				ni.setInitNode(0);
				
				
			// RNI:
				
				InsertionHeuristic fi = new InsertionHeuristic(distances,"FARTHEST_INSERTION");
				fi.setRandomized(true);
				fi.setRandomGen(random_fi);
				fi.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_HIGH);
				fi.setInitNode(0);
			
				
			// BI:
				
				InsertionHeuristic bi = new InsertionHeuristic(distances,"BEST_INSERTION");
				bi.setRandomized(true);
				bi.setRandomGen(random_bi);
				bi.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_HIGH);
				bi.setInitNode(0);
				
				
		// Set up heuristics:
				
			OrderFirstSplitSecondHeuristic nn_h = new OrderFirstSplitSecondHeuristic(nn, split);	
			OrderFirstSplitSecondHeuristic ni_h = new OrderFirstSplitSecondHeuristic(ni, split);
			OrderFirstSplitSecondHeuristic fi_h = new OrderFirstSplitSecondHeuristic(fi, split);
			OrderFirstSplitSecondHeuristic bi_h = new OrderFirstSplitSecondHeuristic(bi, split);
			
			
		// Creates sampling functions:
				
				
			OrderFirstSplitSecondSampling f_nn = new OrderFirstSplitSecondSampling(nn_h,num_iterations,("rnn_high"));
			OrderFirstSplitSecondSampling f_ni = new OrderFirstSplitSecondSampling(ni_h,num_iterations,("rni_high"));
			OrderFirstSplitSecondSampling f_fi = new OrderFirstSplitSecondSampling(fi_h,num_iterations,("rfi_high"));
			OrderFirstSplitSecondSampling f_bi = new OrderFirstSplitSecondSampling(bi_h,num_iterations,("rbi_high"));
			
		// Creates the route pools:
				
			RoutePool pool_nn = new RoutePool();
			RoutePool pool_ni = new RoutePool();
			RoutePool pool_fi = new RoutePool();
			RoutePool pool_bi = new RoutePool();
				
		// Adds the pools:
			
			pools.add(pool_nn);
			pools.add(pool_ni);
			pools.add(pool_fi);
			pools.add(pool_bi);
			
		// Sets the route pools for each heuristic:
			
			f_nn.setRoutePool(pool_nn);
			f_ni.setRoutePool(pool_ni);
			f_fi.setRoutePool(pool_fi);
			f_bi.setRoutePool(pool_bi);
				
			
		// Adds the sampling function:
				
			msh.addSamplingFunction(f_nn);
			msh.addSamplingFunction(f_ni);
			msh.addSamplingFunction(f_fi);
			msh.addSamplingFunction(f_bi);
			
		

	}
	
	/**
	 * This methods adds the sampling functions with a low level of randomization selected by the user
	 * @param data
	 * @param distances_satellite_customers
	 * @param pools
	 * @param msh
	 * @param splits
	 * @param num_iterations
	 * @return
	 */
	public void addSamplingFunctionsLowSE(ArrayDistanceMatrix distances,ArrayList<RoutePool> pools,MSH msh, Split split ,int num_iterations) {

		// Sets the seed for the generation of random numbers:
		
			Random random_nn = new Random(GlobalParameters.SEED+130+1000);
			Random random_ni = new Random(GlobalParameters.SEED+140+1000);
			Random random_fi = new Random(GlobalParameters.SEED+150+1000);
			Random random_bi = new Random(GlobalParameters.SEED+160+1000);
			
		// Initializes the tsp heuristics:
		
				// RNN:
				
				NNHeuristic nn = new NNHeuristic(distances);
				nn.setRandomized(true);
				nn.setRandomGen(random_nn);
				nn.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_LOW);
				nn.setInitNode(0);
				
				
			// RNI:
				
				InsertionHeuristic ni = new InsertionHeuristic(distances,"NEAREST_INSERTION");
				ni.setRandomized(true);
				ni.setRandomGen(random_ni);
				ni.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_LOW);
				ni.setInitNode(0);
				
				
			// RNI:
				
				InsertionHeuristic fi = new InsertionHeuristic(distances,"FARTHEST_INSERTION");
				fi.setRandomized(true);
				fi.setRandomGen(random_fi);
				fi.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_LOW);
				fi.setInitNode(0);
			
				
			// BI:
				
				InsertionHeuristic bi = new InsertionHeuristic(distances,"BEST_INSERTION");
				bi.setRandomized(true);
				bi.setRandomGen(random_bi);
				bi.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_LOW);
				bi.setInitNode(0);
				
				
		// Set up heuristics:
				
			OrderFirstSplitSecondHeuristic nn_h = new OrderFirstSplitSecondHeuristic(nn, split);	
			OrderFirstSplitSecondHeuristic ni_h = new OrderFirstSplitSecondHeuristic(ni, split);
			OrderFirstSplitSecondHeuristic fi_h = new OrderFirstSplitSecondHeuristic(fi, split);
			OrderFirstSplitSecondHeuristic bi_h = new OrderFirstSplitSecondHeuristic(bi, split);
			
			
		// Creates sampling functions:
				
				
			OrderFirstSplitSecondSampling f_nn = new OrderFirstSplitSecondSampling(nn_h,num_iterations,("rnn_high"));
			OrderFirstSplitSecondSampling f_ni = new OrderFirstSplitSecondSampling(ni_h,num_iterations,("rni_high"));
			OrderFirstSplitSecondSampling f_fi = new OrderFirstSplitSecondSampling(fi_h,num_iterations,("rfi_high"));
			OrderFirstSplitSecondSampling f_bi = new OrderFirstSplitSecondSampling(bi_h,num_iterations,("rbi_high"));
			
		// Creates the route pools:
				
			RoutePool pool_nn = new RoutePool();
			RoutePool pool_ni = new RoutePool();
			RoutePool pool_fi = new RoutePool();
			RoutePool pool_bi = new RoutePool();
				
		// Adds the pools:
			
			pools.add(pool_nn);
			pools.add(pool_ni);
			pools.add(pool_fi);
			pools.add(pool_bi);
			
		// Sets the route pools for each heuristic:
			
			f_nn.setRoutePool(pool_nn);
			f_ni.setRoutePool(pool_ni);
			f_fi.setRoutePool(pool_fi);
			f_bi.setRoutePool(pool_bi);
				
			
		// Adds the sampling function:
				
			msh.addSamplingFunction(f_nn);
			msh.addSamplingFunction(f_ni);
			msh.addSamplingFunction(f_fi);
			msh.addSamplingFunction(f_bi);
			

	}
	
	
	/**
	 * This method adds the insertion sampling functions for each route in the routing plan
	 * @param distances
	 * @param pools
	 * @param msh
	 * @param insertors
	 * @param num_iterations
	 */
	public void addSamplingFunctionsInsertion(HashMap<Integer,ArrayDistanceMatrix> distances,ArrayList<RoutePool> pools,MSH msh, HashMap<Integer,Insertor> insertors,int num_iterations) {
		
		// Iterate over all the workers:
		
			for(Route route : this.routing_plan.getRoutes()) {
				
				// Worker:
				
				int worker = (int) route.getAttribute(RouteAttribute.WORKER_ID);
				
				// If the worker is not idle:
				
				if(workers_at_the_depot[worker] == 0 ) {
					

					// Set up heuristics:
							
						InsertionSamplingHeuristic nn_h = new InsertionSamplingHeuristic(route, insertors.get(worker));	
					
						
					// Creates sampling functions:
							
							
						InsertionSampling f_nn = new InsertionSampling(nn_h,num_iterations,("insertion_hh"));
						
					// Creates the route pools:
							
						RoutePool pool_nn = new RoutePool();
							
					// Adds the pools:
						
						pools.add(pool_nn);
						
					// Sets the route pools for each heuristic:
						
						f_nn.setRoutePool(pool_nn);
							
						
					// Adds the sampling function:
							
						msh.addSamplingFunction(f_nn);
					
				}
				
			}
		
	}
	
	/**
	 * Can a worker who is idle at the depot serve the request with a direct trip and return within the day?
	 * This is step (i) of the policies of Zhang et al. (2023), Section 4.4: such a request is accepted without evaluating the future.
	 * @param request
	 */
	private boolean idleWorkerCanServe(int request) {
		Arc go = data.arcs.get("0-"+request);
		Arc back = data.arcs.get(request+"-0");
		if(go == null || back == null || !directTripFits(this.elapsed_time, go.getTime(), data.getService_times().get(request), back.getTime())) {
			return false;
		}
		for(int worker = 0; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
			if(workers_at_the_depot[worker] == 1 && this.elapsed_time >= workers_last_arrival_the_depot[worker]) {
				return true;
			}
		}
		return false;
	}
	
	/**
	 * Does a trip from the depot that leaves now end within the day? 
	 * @param go_time driving time to the request, with parking
	 */
	static boolean directTripFits(double current_time, double go_time, double service_time, double back_time) {
		return current_time + go_time + service_time + back_time <= GlobalParameters.ROUTE_DURATION_LIMIT;
	}
	
	/**
	 * This method creates an insertion sampling function for each worker which is currently idle
	 * @param distances
	 * @param pools
	 * @param msh
	 * @param insertors
	 * @param num_iterations
	 */
	public void addSamplingFunctionsInsertion_idle(HashMap<Integer,ArrayDistanceMatrix> distances,ArrayList<RoutePool> pools,MSH msh, HashMap<Integer,Insertor> insertors,int num_iterations) {
		
		// Iterate over all the workers:
		
			for(int worker = 0 ; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
				
				// If the worker is idle:
				
				if(workers_at_the_depot[worker] == 1 && this.elapsed_time >= workers_last_arrival_the_depot[worker]){// && workers_departed_from_depot[worker] == 0) {
					

					// Set up heuristics:
							
						InsertionSamplingHeuristic nn_h = new InsertionSamplingHeuristic(null, insertors.get(worker));	
					
						
					// Creates sampling functions:
							
							
						InsertionSampling f_nn = new InsertionSampling(nn_h,num_iterations,("insertion_idle_hh"));
						
					// Creates the route pools:
							
						RoutePool pool_nn = new RoutePool();
							
					// Adds the pools:
						
						pools.add(pool_nn);
						
					// Sets the route pools for each heuristic:
						
						f_nn.setRoutePool(pool_nn);
							
						
					// Adds the sampling function:
							
						msh.addSamplingFunction(f_nn);
					
				}
				
			}
		
	}
	
	/**
	 * This methods adds the sampling functions with a high level of randomization selected by the user
	 * @param data
	 * @param distances_satellite_customers
	 * @param pools
	 * @param msh
	 * @param splits
	 * @param num_iterations
	 * @return
	 */
	public void addSamplingFunctionsHighSEVariant(HashMap<Integer,ArrayDistanceMatrix> distances,ArrayList<RoutePool> pools,MSH msh, HashMap<Integer,Split> splits,int num_iterations) {

		// Iterate over all the workers:
		
		for(int worker = 0 ; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
			
			// If the worker is not idle:
			
			if(this.elapsed_time >= workers_last_arrival_the_depot[worker]) {
					
				// Sets the seed for the generation of random numbers:
				
					Random random_nn = new Random(GlobalParameters.SEED+90+1000*worker);
					Random random_ni = new Random(GlobalParameters.SEED+100+1000*worker);
					Random random_fi = new Random(GlobalParameters.SEED+110+1000*worker);
					Random random_bi = new Random(GlobalParameters.SEED+120+1000*worker);
					
				// Initializes the tsp heuristics:
				
						// RNN:
						
						NNHeuristic nn = new NNHeuristic(distances.get(worker));
						nn.setRandomized(true);
						nn.setRandomGen(random_nn);
						nn.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_HIGH_RN);
						nn.setInitNode(0);
						
						
					// RNI:
						
						InsertionHeuristic ni = new InsertionHeuristic(distances.get(worker),"NEAREST_INSERTION");
						ni.setRandomized(true);
						ni.setRandomGen(random_ni);
						ni.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_HIGH);
						ni.setInitNode(0);
						
						
					// RNI:
						
						InsertionHeuristic fi = new InsertionHeuristic(distances.get(worker),"FARTHEST_INSERTION");
						fi.setRandomized(true);
						fi.setRandomGen(random_fi);
						fi.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_HIGH);
						fi.setInitNode(0);
					
						
					// BI:
						
						
							if(distances.get(worker).size() > 3) {
								InsertionHeuristic bi = new InsertionHeuristic(distances.get(worker),"BEST_INSERTION");
								bi.setRandomized(true);
								bi.setRandomGen(random_bi);
								bi.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_HIGH);
								bi.setInitNode(0);
								OrderFirstSplitSecondHeuristic bi_h = new OrderFirstSplitSecondHeuristic(bi, splits.get(worker));
								OrderFirstSplitSecondSampling f_bi = new OrderFirstSplitSecondSampling(bi_h,num_iterations,("rbi_high"));
								RoutePool pool_bi = new RoutePool();
								pools.add(pool_bi);
								f_bi.setRoutePool(pool_bi);
								msh.addSamplingFunction(f_bi);
								
							}
						
						
						
						
				// Set up heuristics:
						
					OrderFirstSplitSecondHeuristic nn_h = new OrderFirstSplitSecondHeuristic(nn, splits.get(worker));	
					OrderFirstSplitSecondHeuristic ni_h = new OrderFirstSplitSecondHeuristic(ni, splits.get(worker));
					OrderFirstSplitSecondHeuristic fi_h = new OrderFirstSplitSecondHeuristic(fi, splits.get(worker));
					
					
				// Creates sampling functions:
						
						
					OrderFirstSplitSecondSampling f_nn = new OrderFirstSplitSecondSampling(nn_h,num_iterations,("rnn_high"));
					OrderFirstSplitSecondSampling f_ni = new OrderFirstSplitSecondSampling(ni_h,num_iterations,("rni_high"));
					OrderFirstSplitSecondSampling f_fi = new OrderFirstSplitSecondSampling(fi_h,num_iterations,("rfi_high"));
					
				// Creates the route pools:
						
					RoutePool pool_nn = new RoutePool();
					RoutePool pool_ni = new RoutePool();
					RoutePool pool_fi = new RoutePool();
						
				// Adds the pools:
					
					pools.add(pool_nn);
					pools.add(pool_ni);
					pools.add(pool_fi);
					
				// Sets the route pools for each heuristic:
					
					f_nn.setRoutePool(pool_nn);
					f_ni.setRoutePool(pool_ni);
					f_fi.setRoutePool(pool_fi);
						
					
				// Adds the sampling function:
						
					msh.addSamplingFunction(f_nn);
					msh.addSamplingFunction(f_ni);
					msh.addSamplingFunction(f_fi);
					
			}
			
		}
		
		

	}
	
	/**
	 * This methods adds the sampling functions with a high level of randomization selected by the user
	 * @param data
	 * @param distances_satellite_customers
	 * @param pools
	 * @param msh
	 * @param splits
	 * @param num_iterations
	 * @return
	 */
	public void addSamplingFunctionsLowSEVariant(HashMap<Integer,ArrayDistanceMatrix> distances,ArrayList<RoutePool> pools,MSH msh, HashMap<Integer,Split> splits,int num_iterations) {

		// Iterate over all the workers:
		
		for(int worker = 0 ; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
			
			// If the worker is not idle:
			
			//System.out.println(worker+" - "+this.elapsed_time+" - "+workers_last_arrival_the_depot[worker]);
			
			if(this.elapsed_time >= workers_last_arrival_the_depot[worker]) {
				
				// Sets the seed for the generation of random numbers:
				
					Random random_nn = new Random(GlobalParameters.SEED+90+1000*worker);
					Random random_ni = new Random(GlobalParameters.SEED+100+1000*worker);
					Random random_fi = new Random(GlobalParameters.SEED+110+1000*worker);
					Random random_bi = new Random(GlobalParameters.SEED+120+1000*worker);
					
				// Initializes the tsp heuristics:
				
						// RNN:
						
						NNHeuristic nn = new NNHeuristic(distances.get(worker));
						nn.setRandomized(true);
						nn.setRandomGen(random_nn);
						nn.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_LOW);
						nn.setInitNode(0);
						
						
					// RNI:
						
						InsertionHeuristic ni = new InsertionHeuristic(distances.get(worker),"NEAREST_INSERTION");
						ni.setRandomized(true);
						ni.setRandomGen(random_ni);
						ni.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_LOW);
						ni.setInitNode(0);
						
						
					// RNI:
						
						InsertionHeuristic fi = new InsertionHeuristic(distances.get(worker),"FARTHEST_INSERTION");
						fi.setRandomized(true);
						fi.setRandomGen(random_fi);
						fi.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_LOW);
						fi.setInitNode(0);
					
						
					// BI:
						
						if(distances.get(worker).size() > 3) {
							InsertionHeuristic bi = new InsertionHeuristic(distances.get(worker),"BEST_INSERTION");
							bi.setRandomized(true);
							bi.setRandomGen(random_bi);
							bi.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_LOW);
							bi.setInitNode(0);
							OrderFirstSplitSecondHeuristic bi_h = new OrderFirstSplitSecondHeuristic(bi, splits.get(worker));
							OrderFirstSplitSecondSampling f_bi = new OrderFirstSplitSecondSampling(bi_h,num_iterations,("rbi_high"));
							RoutePool pool_bi = new RoutePool();
							pools.add(pool_bi);
							f_bi.setRoutePool(pool_bi);
							msh.addSamplingFunction(f_bi);
						}
						
				// Set up heuristics:
						
					OrderFirstSplitSecondHeuristic nn_h = new OrderFirstSplitSecondHeuristic(nn, splits.get(worker));	
					OrderFirstSplitSecondHeuristic ni_h = new OrderFirstSplitSecondHeuristic(ni, splits.get(worker));
					OrderFirstSplitSecondHeuristic fi_h = new OrderFirstSplitSecondHeuristic(fi, splits.get(worker));
					
					
				// Creates sampling functions:
						
						
					OrderFirstSplitSecondSampling f_nn = new OrderFirstSplitSecondSampling(nn_h,num_iterations,("rnn_high"));
					OrderFirstSplitSecondSampling f_ni = new OrderFirstSplitSecondSampling(ni_h,num_iterations,("rni_high"));
					OrderFirstSplitSecondSampling f_fi = new OrderFirstSplitSecondSampling(fi_h,num_iterations,("rfi_high"));
					
				// Creates the route pools:
						
					RoutePool pool_nn = new RoutePool();
					RoutePool pool_ni = new RoutePool();
					RoutePool pool_fi = new RoutePool();
						
				// Adds the pools:
					
					pools.add(pool_nn);
					pools.add(pool_ni);
					pools.add(pool_fi);
					
				// Sets the route pools for each heuristic:
					
					f_nn.setRoutePool(pool_nn);
					f_ni.setRoutePool(pool_ni);
					f_fi.setRoutePool(pool_fi);
						
					
				// Adds the sampling function:
						
					msh.addSamplingFunction(f_nn);
					msh.addSamplingFunction(f_ni);
					msh.addSamplingFunction(f_fi);
					
				
			}
			
		}
		
		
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
			
		}else {
			chain_format = (String)r.getAttribute(RouteAttribute.CHAIN_FORMAT);
		}
		
		
		return chain_format;
	}
	
	/**
	 * This method computes the list of node that should be consider during the re-opt!
	 * 
	 * @return
	 */
	public ArrayList<Integer> computeNodesNotServedNorRejected() {
		
		ArrayList<Integer> nodes_to_consider = new ArrayList<Integer>();
		nodes_to_consider.add(0);
		for(int i = 1; i < data.number_nodes; i++) {
			
			if(was_rejected[i] == 0 && was_revealed[i] == 1 && was_served[i] == 0) {
				nodes_to_consider.add(i);
			}
			
		}
		return nodes_to_consider;
	}
	
	
}
