package simulation;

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
import msh.InitialSolutionMyopicAssembler;
import msh.InsertionSampling;
import msh.MSH;
import msh.OrderFirstSplitSecondSampling;
import msh.ReOptSetPartitioningSolverMaxTasksFullRollout;
import parameters.GlobalParameters;
import split.InsertorConditional;
import split.InsertorConditionalIdle;
import split.SplitConditional;
import split.SplitPLRP;
import core.Split;
import core.VRPSolution;

import java.io.File;
import java.io.FileNotFoundException;
import java.io.IOException;
import java.io.PrintWriter;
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

public class FullRollout {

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
	 * Vector that stores the status of each task. Has already departed from the depot or is it still idle?
	 */
	public int[] workers_departed_from_depot;

	
	public GRBEnv grb_env;
	
	/**
	 * This method creates a new Simulator.
	 * @param data
	 */
	public FullRollout(DataHandler data) {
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
		was_accepted = new int[data.number_ondemand+data.number_scheduled+1];
		was_served = new int[data.number_ondemand+data.number_scheduled+1];
		was_revealed = new int[data.number_ondemand+data.number_scheduled+1];
		was_revealed[0] = 1;
		was_rejected = new int[data.number_ondemand+data.number_scheduled+1];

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
		
		int count_rollout = 0;
		
		// Iterate over the events: (Advance the clock)
		
		for(Event current_event : data.events) {
			
			if(current_event.getClock_time() > elapsed_time && count_rollout < 1) { //We only have run this once.
				
				// Update the rollout counter:
				
				count_rollout++;
				
				// Update the event counter:
				
				event_id++;
				
				
				// If the event is the arrival of a new request:
					
					if(current_event.getDescription().equals("OnDemandArrival")) {
						
						// Update the clock:
						
							elapsed_time = current_event.getClock_time();
						
							if(GlobalParameters.PRINT_IN_CONSOLE) {
								System.out.println("\tA new request arrived at "+elapsed_time+" min");
								System.out.println("\t\tCurrent objective function: "+this.objective_function);
							}
							
						// Update the number of revealed tasks: (Reveals all the tasks immediately 
							
							for(int task = 0; task < was_revealed.length;task++) {
								was_revealed[task] = 1;
								number_tasks_revealed++;
							}
							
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
									
							}catch(Exception e) {
								
								System.out.println("Error while re-opt in the full rollout "+current_event);
								e.printStackTrace();
								System.exit(0);
								
							}
							
							if(GlobalParameters.PRINT_IN_CONSOLE) {
								System.out.println("-----------------------------------------------------------------");
								System.out.println("");
							}
							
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
		    directoryName += "_"+GlobalParameters.NUMBER_WORKERS+"_"+GlobalParameters.SEED;
			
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
					    	ArrayList<Double> arrival_times = (ArrayList<Double>) route.getAttribute(RouteAttribute.ARRIVAL_TIMES);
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
	 */
	@SuppressWarnings("unchecked")
	public void reoptimizeCurrentSolution(ArrayList<Integer> notServed) throws IOException {
		
		if(GlobalParameters.PRINT_IN_CONSOLE) {
			System.out.println("\t\tStarting to re-optimize the current solution...");
		}
		
		// Multi-space sampling heuristic implementation:
		
			// 1. Compute distance and time matrices:
		
				// Depot to customers distance matrix
				
					HashMap<Integer,ArrayDistanceMatrix> driving_distances = new HashMap<Integer,ArrayDistanceMatrix>();
					HashMap<Integer,ArrayDistanceMatrix> walking_distances = new HashMap<Integer,ArrayDistanceMatrix>();
					
					HashMap<Integer,ArrayDistanceMatrix> walking_distances_route = new HashMap<Integer,ArrayDistanceMatrix>();
					HashMap<Integer,ArrayDistanceMatrix> driving_distances_route = new HashMap<Integer,ArrayDistanceMatrix>();
					HashMap<Integer,ArrayDistanceMatrix> driving_times_route = new HashMap<Integer,ArrayDistanceMatrix>();
					HashMap<Integer,ArrayDistanceMatrix> walking_times_route = new HashMap<Integer,ArrayDistanceMatrix>();
					
					HashMap<Integer,ArrayDistanceMatrix> walking_distances_newreq = new HashMap<Integer,ArrayDistanceMatrix>();
					HashMap<Integer,ArrayDistanceMatrix> driving_distances_newreq = new HashMap<Integer,ArrayDistanceMatrix>();
					HashMap<Integer,ArrayDistanceMatrix> driving_times_newreq = new HashMap<Integer,ArrayDistanceMatrix>();
					HashMap<Integer,ArrayDistanceMatrix> walking_times_newreq = new HashMap<Integer,ArrayDistanceMatrix>();
					
					
					for(int worker = 0 ; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
						
						driving_distances.put(worker, new DepotToAllDrivingDistanceMatrix(data,notServed,workers_destinations[worker]));
						walking_distances.put(worker, new DepotToAllWalkingDistanceMatrix(data,notServed,workers_destinations[worker]));
							
						if(workers_departed_from_depot[worker] == 0) {
							driving_distances_newreq.put(worker, new DepotToNewRequestDrivingDistanceMatrix(data,notServed));
							driving_times_newreq.put(worker, new DepotToNewRequestDrivingTimesMatrix(data,notServed));
							walking_times_newreq.put(worker, new DepotToNewRequestWalkingTimesMatrix(data,notServed));
							walking_distances_newreq.put(worker, new DepotToNewRequestWalkingDistancesMatrix(data,notServed));
							
						}
						
					}
					
					for(Route route : routing_plan.getRoutes()) {
						int worker = (int)route.getAttribute(RouteAttribute.WORKER_ID);
						driving_distances_route.put(worker, new RouteToOndemandDrivingDistanceMatrix(data,notServed,workers_destinations[worker],(ArrayList<Integer>)route.getAttribute(RouteAttribute.STOPS)));
						driving_times_route.put(worker, new RouteToOndemandDrivingTimesMatrix(data,notServed,workers_destinations[worker],(ArrayList<Integer>)route.getAttribute(RouteAttribute.STOPS)));
						walking_times_route.put(worker, new RouteToOndemandWalkingTimesMatrix(data,notServed,workers_destinations[worker],(ArrayList<Integer>)route.getAttribute(RouteAttribute.STOPS)));
						walking_distances_route.put(worker, new RouteToOndemandWalkingDistanceMatrix(data,notServed,workers_destinations[worker],(ArrayList<Integer>)route.getAttribute(RouteAttribute.STOPS)));
						
					}

					
				// Depot to customers driving times matrix
					
					HashMap<Integer,ArrayDistanceMatrix> driving_times = new HashMap<Integer,ArrayDistanceMatrix>();
					
					for(int worker = 0 ; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
						
						driving_times.put(worker, new DepotToAllDrivingTimesMatrix(data,notServed,workers_destinations[worker]));

					}

					
				// Depot to customers walking times matrix
					
					HashMap<Integer,ArrayDistanceMatrix> walking_times = new HashMap<Integer,ArrayDistanceMatrix>();
					
					for(int worker = 0 ; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
						
						walking_times.put(worker, new DepotToAllWalkingTimesMatrix(data,notServed,workers_destinations[worker]));

					}
						
			// 2. Initializes an array to store all the route pools. We will have one pool for each worker/tspHeuristic
						
				ArrayList<RoutePool> pools = new ArrayList<RoutePool>();			
					
			// 3. Creates an assembler:
				
				AssemblyFunction assembler = null;
				//if(GlobalParameters.POLICY == 1 || GlobalParameters.POLICY == 2) {
				//	assembler = new ReOptSetPartitioningSolver(this.grb_env,this.routing_plan,(data.number_scheduled+data.number_ondemand+1),true,was_accepted,was_served,was_revealed,was_rejected, idle_workers,workers_departed_from_depot,workers_returned_to_depot,event_id);//GUROBI
				//}
				//if(GlobalParameters.POLICY == 3) {
					assembler = new ReOptSetPartitioningSolverMaxTasksFullRollout(this.grb_env,this.routing_plan,(data.number_scheduled+data.number_ondemand+1),true,was_accepted,was_served,was_revealed,was_rejected, idle_workers,workers_departed_from_depot,workers_returned_to_depot,event_id);//GUROBI					
				//}
				
			// 4. Initializes the MSH object with the assembler and the # of threads:
				
				MSH msh = new MSH(assembler,GlobalParameters.THREADS);	
				
			// 5. Initializes the split algorithm: 
				
				// Build an arraylist with the service times, while considering only the unserved nodes:
				
					ArrayList<Double> service_times = new ArrayList<Double>();
					for(Integer node : notServed) {
						
						service_times.add(data.getService_times().get(node));
						
					}
				
				// Initializes the data structures to store the splits algorithms and the insertors:
					
					HashMap<Integer,Split> splits = new HashMap<Integer,Split>();
					HashMap<Integer,Insertor> insertors = new HashMap<Integer,Insertor>();
					HashMap<Integer,Insertor> insertors_idle = new HashMap<Integer,Insertor>();
					
				// For each worker it creates a split and an insertor:
					
					for(int worker = 0 ; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
						
						Split split = new SplitConditional(driving_distances.get(worker),driving_times.get(worker),walking_distances.get(worker),walking_times.get(worker),GlobalParameters.ROUTE_DURATION_LIMIT-workers_arrival_times_destinations[worker],GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT-workers_available_walk_distance[worker],service_times,notServed,worker,workers_destinations[worker],data.number_scheduled+1);	
						splits.put(worker, split);
							
						if(workers_departed_from_depot[worker] == 0) {
							Insertor insertor = new InsertorConditionalIdle(driving_distances_newreq.get(worker),driving_times_newreq.get(worker),walking_times_newreq.get(worker),GlobalParameters.ROUTE_DURATION_LIMIT-workers_arrival_times_destinations[worker],GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT-workers_available_walk_distance[worker],data.getService_times(),notServed,worker,workers_destinations[worker],data.number_scheduled+1);
							insertors_idle.put(worker, insertor);
						}
						
					}
				
					for(Route route : this.routing_plan.getRoutes()) {
						
						int worker = (int) route.getAttribute(RouteAttribute.WORKER_ID);
						Insertor insertor = new InsertorConditional(driving_distances_route.get(worker),driving_times_route.get(worker),walking_distances_route.get(worker),walking_times_route.get(worker),GlobalParameters.ROUTE_DURATION_LIMIT-workers_arrival_times_destinations[worker],GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT-workers_available_walk_distance[worker],data.getService_times(),notServed,worker,workers_destinations[worker],data.number_scheduled+1);
						insertors.put(worker, insertor);
										
					}

			// 6. Number of iterations for each TSP heuristc:
				
				int num_iterations = (int) Math.ceil(GlobalParameters.MSH_NUM_ITERATIONS/(8*GlobalParameters.NUMBER_WORKERS));
				if(num_iterations < 1) {
					num_iterations = 1;
				}
				
			// 7. Set-up of the sampling functions: 
				
					// With a high level of randomization:
					
						this.addSamplingFunctionsHighSEVariant(driving_distances,pools,msh,splits,num_iterations);
					
					// With a low level of randomization:
					
						this.addSamplingFunctionsLowSEVariant(driving_distances,pools,msh,splits,num_iterations);
				
						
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
				}
				
		
		if(GlobalParameters.PRINT_IN_CONSOLE) {
			System.out.println("\t\tFinished re-optimizing the current solution...");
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
		
		// Main logic for the MSH !	
		
			// 1. Distance matrices:
			
				// Depot to customers distance matrix
				
					ArrayDistanceMatrix driving_distances = null;
					driving_distances = new DepotToScheduledDrivingDistanceMatrix(data);
	
				// Depot to customers distance matrix
					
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
				assembler = new InitialSolutionMyopicAssembler(this.grb_env,data.number_scheduled,true);//GUROBI
	
			// 4. Initializes the MSH object with the assembler and the # of threads:
				
				MSH msh = new MSH(assembler,GlobalParameters.THREADS);	
				
			// 5. Initializes the split algorithm: 
				
				Split split = new SplitPLRP(driving_distances,driving_times,walking_distances,walking_times,data);	
				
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
				}
				
				//this.routing_plan = assembler.solution;
				
		if(GlobalParameters.PRINT_IN_CONSOLE) {
			System.out.println("\tFinished building the initial solution...");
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

						was_served[stops.get(0)] = 1;
						
						
					}
					
				// If the elapsed time is higher than the last arrival: it means the route is finished	
				
					if(this.elapsed_time > arrivals.get(arrivals.size()-1)) {
						for(int i = 0; i < arrivals.size()-1;i++) {
							if(stops.get(i) > data.number_scheduled && was_served[stops.get(i)] == 0) {
								reward--;
							}

							was_served[stops.get(i)] = 1;
							
							
						}
						route.setAttribute(RouteAttribute.ACTUAL_TIME, arrivals.get(arrivals.size()-1));
						route.setAttribute(RouteAttribute.ACTUAL_LOCATION, stops.get(arrivals.size()-1));
						route.setAttribute(RouteAttribute.ACTUAL_WALK_DISTANCE, walks_dists.get(arrivals.size()-1));
						
						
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
		
										
									}else {
										if(stops.get(j) > data.number_scheduled && was_served[stops.get(j)] == 0) {
											reward--;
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
								was_served[stops.get(i+1)] = 1;
								
							}
							
						}else if(this.elapsed_time > arrivals.get(i) && arrivals.get(i+1) <= this.elapsed_time ){
							
							if(stops.get(i+1) > data.number_scheduled && was_served[stops.get(i+1)] == 0) {
								reward--;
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
						System.out.println("\t\t\tCurrent information. Stops: "+stops.toString()+" Arrival Times: "+arrivals.toString()+" Worker ID: "+currentWorker+" Actual location: "+route.getAttribute(RouteAttribute.ACTUAL_LOCATION)+" Actual time: "+route.getAttribute(RouteAttribute.ACTUAL_TIME)+" - Parking status: "+parking_stops.toString());
					}
					
				// Store the information of the worker for easy access:
					
					workers_destinations[currentWorker] = (int)route.getAttribute(RouteAttribute.ACTUAL_LOCATION);
					workers_arrival_times_destinations[currentWorker] = (double)route.getAttribute(RouteAttribute.ACTUAL_TIME);
					workers_available_walk_distance[currentWorker] = (double)route.getAttribute(RouteAttribute.ACTUAL_WALK_DISTANCE);
					
					if(workers_destinations[currentWorker] != 0) {
						
						workers_departed_from_depot[currentWorker] = 1;
					}
					if(workers_destinations[currentWorker] == 0) {
						workers_returned_to_depot[currentWorker] = 1;
					}
				
				// Update the worker counter:
					
					currentWorker++;
				
			}
			
			if(GlobalParameters.PRINT_IN_CONSOLE) {
				System.out.println("\t\t\tCurrent information. Workers departed: "+Arrays.toString(workers_departed_from_depot)+" Workers returned: "+Arrays.toString(workers_returned_to_depot));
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
									
								}
							}
						}else {
							route.setAttribute(RouteAttribute.ACTUAL_TIME, arrivals.get(i+1));
							route.setAttribute(RouteAttribute.ACTUAL_LOCATION, stops.get(i+1));
							route.setAttribute(RouteAttribute.ACTUAL_WALK_DISTANCE, walks_dists.get(i+1));
							was_served[stops.get(i+1)] = 1;
							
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
				
				if(workers_returned_to_depot[worker] == 0) {
					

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
				
				
				// If the worker is not idle:
				
				if(workers_departed_from_depot[worker] == 0) {
					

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
			
			if(workers_returned_to_depot[worker] == 0) {
				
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
			
			if(workers_returned_to_depot[worker] == 0) {
				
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
			//System.out.println(chain);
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
				//System.out.println("Only walking: "+chain_format);
				parts = chain_format.split(";");
				String last_part = parts[parts.length-1];
				String[] arc_comp = last_part.replace("(", "").replace(")", "").split("_");
				chain_format = "";
				for(int i = 0; i < parts.length-1;i++) {
					chain_format += parts[i]+";";
				}
				//System.out.println(chain_format);
				chain_format += "("+arc_comp[0]+"_"+start_node+")";
				chain_format += ";("+start_node+"-"+0+");";
				
	 		}
			//chain_format = chain_format.replace("(0_", ("("+start_node+"_"));
			//chain_format = chain_format.replace("_0)", ("_"+start_node+")"));
			//chain_format = chain_format.replace("(0-", ("("+start_node+"-"));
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
