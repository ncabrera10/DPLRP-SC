package director;

import java.io.File;
import java.io.FileNotFoundException;
import java.io.IOException;
import java.io.PrintWriter;
import java.util.ArrayList;

import dataStructures.DataHandler;
import parameters.GlobalParameters;
import simulation.Simulator;

/**
 * This class directs the solution process.
 * 
 * It triggers the solution of the MDP.
 * 
 * @author nicolas.cabrera-malik
 *
 */
public class Solver {

	/**
	 * Instance data file name.
	 */
	private String instance_identifier;
	
	/**
	 * This method creates a new solver instance. This will trigger the solution of the MDP.
	 * @param instance_name
	 * @throws IOException
	 */
	public Solver(String instance_name) throws IOException {
		
		// Stores key information:
		
			this.instance_identifier = instance_name;

		// Reads the instance selected by the user:
		
			DataHandler data = new DataHandler(this.instance_identifier);
			
			if(GlobalParameters.PRINT_IN_CONSOLE) {
				System.out.println("Finished reading the instance");
			}
			
		// Solve the MDP:
			
			solveMDP(data);
			
	}
	
	/**
	 * This method triggers the solution of the MDP
	 * @param data
	 */
	public void solveMDP(DataHandler data) {
		
		// Starts the clock:
		
			Double ITime = (double) System.nanoTime();	
			
		// Solves the MDP:
			
			if(GlobalParameters.PRINT_IN_CONSOLE) {
				System.out.println("Starting to solve the MDP!");
			}
			
			Simulator simulator = new Simulator(data);
			simulator.simulate_policy_reoptimize();
			
		// Stops the clock
			
			Double FTime = (double) System.nanoTime();
								
		// Computes the computational time:
									
			Double compTime = ((FTime-ITime)/1000000000);
			
			if(GlobalParameters.PRINT_IN_CONSOLE) {
				System.out.println("It took: "+compTime+" seconds to solve the MDP with the selected algorithm.");
			}
			
		// Print statistics:
			
			try {
				this.printStatistics(data,simulator);
			}catch(Exception e) {
				System.out.println("Error printing the statistics");
				e.printStackTrace();
				System.exit(0);
				
			}
			
					
	}
	
	/**
	 * This method prints key statistics of the simulation procedure
	 * @param data
	 * @throws FileNotFoundException 
	 */
	public void printStatistics(DataHandler data,Simulator simulator) throws FileNotFoundException {
		
		// Directory to print the file:
		
			String directoryName = GlobalParameters.RESULT_FOLDER+data.getData_file();
			directoryName = directoryName.replace(".txt", "");
			
		// Checks if the folder exists:
		    
		    File directory = new File(directoryName);
		    if (! directory.exists()){
		        directory.mkdir();
		    }
			    
		    String[] parts = data.getData_file().replace(".txt", "").split("_");
		    int seed = Integer.parseInt(parts[1]);
		    double dynamism_degree = Double.parseDouble(parts[2]);
		    double arrival_rate = Double.parseDouble(parts[3]);
		    String distribution = parts[4];
		    int series = Integer.parseInt(parts[5]);
		    int num_workers = Integer.parseInt(parts[6]);
		    
		// Create the print writer:
		
			PrintWriter pw = new PrintWriter(new File(directoryName+"/SummaryStatistics.txt"));
		
		// Print key stats:
			
			pw.println("Instance;Policy;Seed;NumberWorkers;NumberScheduled;NumberDynamic;ObjectiveFunction;MinTime;MaxTime;AvgTime;Replicate;DynamismDegree;ArrivalRate;Distribution;Series;NumWorkers");
			String inst_name = instance_identifier.replace(".txt", "");
			pw.println(inst_name+";"+GlobalParameters.POLICY_NAME+";"+GlobalParameters.SEED+";"+GlobalParameters.NUMBER_WORKERS+";"+data.number_scheduled+";"+data.number_ondemand+";"+simulator.objective_function+";"+data.stats.shortest_time+";"+data.stats.longest_time+";"+(data.stats.total_time/data.stats.subproblem_cputimes.size())
					+";"+seed+";"+dynamism_degree+";"+arrival_rate+";"+distribution+";"+series+";"+num_workers);
			
			//if(GlobalParameters.PRINT_IN_CONSOLE) {
				System.out.println("Key statistics:");
				System.out.println("\tInstance:"+instance_identifier);
				System.out.println("\tObjectiveFunction: "+simulator.objective_function);
				System.out.println("\tMinTimeSubProblem (sec): "+data.stats.shortest_time);
				System.out.println("\tMaxTimeSubProblem (sec): "+data.stats.longest_time);
				System.out.println("\tAvgTimeSubProblem (sec): "+data.stats.total_time/data.stats.subproblem_cputimes.size());
				System.out.println("\tNumSubProblem: "+data.stats.subproblem_cputimes.size());
				
			//}
			
		// Print the routes that each technician followed:
			
			printRoutesFollowed(data,simulator);
			
		// Print the decision taken for each on-demand request:
			
			printDecisions(directoryName,simulator);
			printTrips(directoryName,simulator);
			
		// Close the print writer:
		
			pw.close();
	}
	
	/**
	 * This method prints the decision taken for each on-demand request
	 * 
	 * @param directoryName
	 * @param simulator
	 * @throws FileNotFoundException
	 */
	public void printDecisions(String directoryName,Simulator simulator) throws FileNotFoundException {
		
		PrintWriter pw = new PrintWriter(new File(directoryName+"/Decisions.txt"));
		pw.println(Simulator.DECISIONS_HEADER);
		for(String decision : simulator.decisions) {
			pw.println(decision);
		}
		pw.close();
	}
	
	/**
	 * This method prints the trips of the workers with their departure times. Nodes have the same numbers as in ActualRoutes.txt.
	 * 
	 * @param directoryName
	 * @param simulator
	 * @throws FileNotFoundException
	 */
	public void printTrips(String directoryName,Simulator simulator) throws FileNotFoundException {
		
		PrintWriter pw = new PrintWriter(new File(directoryName+"/Trips.txt"));
		pw.println(Simulator.TRIPS_HEADER);
		for(String trip : simulator.trips) {
			pw.println(trip);
		}
		pw.close();
	}
	
	/**
	 * This method prints the routes followed into a txt file, for easy plotting
	 * 
	 * @param data
	 * @param simulator
	 * @throws FileNotFoundException
	 */
	public void printRoutesFollowed(DataHandler data,Simulator simulator) throws FileNotFoundException {
		
		// Directory to print the file:
		
			String directoryName = GlobalParameters.RESULT_FOLDER+data.getData_file();
			directoryName = directoryName.replace(".txt", "");
			
		// Create the print writer:
				
			PrintWriter pw = new PrintWriter(new File(directoryName+"/ActualRoutes.txt"));
			PrintWriter pw2 = new PrintWriter(new File(directoryName+"/RoutesStatistics.txt"));
			
			// Iterate over the workers:
			
			//if(GlobalParameters.PRINT_IN_CONSOLE) {
				System.out.println("Instance: "+directoryName);
				System.out.println("Routes information: ");
				System.out.println("\tWorker\tTotal time\tWaiting time\tService time\tParking time\tMoving time\tDriving distance\tWalking distance");
			//}
			pw2.println("Instance;Policy;Seed;NumberWorkers;NumberScheduled;NumberDynamic;Worker;TotalTime;WaitingTime;ServiceTime;ParkingTime;MovingTime;DrivingDistance;WalkingDistance;Replicate;DynamismDegree;ArrivalRate;Distribution;Series;NumWorkers");
			
			String[] parts = data.getData_file().replace(".txt", "").split("_");
		    int seed = Integer.parseInt(parts[1]);
		    double dynamism_degree = Double.parseDouble(parts[2]);
		    double arrival_rate = Double.parseDouble(parts[3]);
		    String distribution = parts[4];
		    int series = Integer.parseInt(parts[5]);
		    int num_workers = Integer.parseInt(parts[6]);
		    
			for(int worker = 0; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
				
				// Recover the stops and the parking status at each stop:
				
					ArrayList<Integer> stops = (ArrayList<Integer>)simulator.actual_routes.get(worker);
					ArrayList<Integer> parking_sit = (ArrayList<Integer>)simulator.status_routes.get(worker);
					stops.add(0);
					parking_sit.add(-1);
					
					// Initializes the current parking spot and the parking status:
			    	
					int parking_spot = -1;
					boolean returned_to_parking = false;
					double parking_time = 0.0;
					double service_time = 0.0;
					double walking_distance = 0.0;
					double driving_distance = 0.0;
					double total_time = 0.0;
					double waiting_time = 0.0;
					double moving_time = 0.0;
					
					//if(simulator.workers_departed_from_depot[worker] == 1) {
					//	total_time = simulator.departure_times.get(worker);
					//}
					waiting_time = simulator.waiting_times_at_depot.get(worker);
					
				// Iterates over the stops in the route:
					
					for(int i = 1 ; i < stops.size(); i++) {
			    		
			    		// Tail and head:
			    			
			    			int tail = stops.get(i-1);
			    			int head = stops.get(i);

			    			// Check if the car is parked:
			    			
			    			if(parking_sit.get(i) == -1 && !returned_to_parking) {
			    				if(tail != head) {
			    					double arc_driving_time = data.arcs.get(tail+"-"+head).getTime();
				    				double arc_driving_dist = data.arcs.get(tail+"-"+head).getDistance();
					    			double head_service_time = data.getService_times().get(head);
					    			if(head != 0) {
					    				parking_time += GlobalParameters.PARKING_TIME_MIN;
					    				moving_time -= GlobalParameters.PARKING_TIME_MIN;
					    			}
					    			
					    			service_time += head_service_time;
					    			walking_distance += 0;
					    			driving_distance += arc_driving_dist;
					    			//total_time += (head_service_time + arc_driving_time);
					    			moving_time += arc_driving_time;
					    			pw.println((stops.get(i-1)+1)+";"+(stops.get(i)+1)+";"+1+";"+worker); // Print a driving arc
				    			}
			    				
			    			}else {

			    				double arc_walking_time = data.arcs.get(tail+"_"+head).getTime();
			    				double arc_walking_dist = data.arcs.get(tail+"_"+head).getDistance();
			    				double head_service_time = data.getService_times().get(head);
			    				
			    				if(stops.get(i) == parking_spot) {
			    					returned_to_parking = false;
			    					parking_spot = -1;
			    					parking_time += 0;
					    			service_time += 0;
					    			walking_distance += arc_walking_dist;
					    			driving_distance += 0;
					    			//total_time += (arc_walking_time);
					    			moving_time += arc_walking_time;
			    				}else {
			    					if(parking_spot == -1) {
			    						parking_spot = stops.get(i-1);
			    					}
			    					returned_to_parking = true;
			    					parking_time += 0;
					    			service_time += head_service_time;
					    			walking_distance += arc_walking_dist;
					    			driving_distance += 0;
					    			moving_time += arc_walking_time;
					    			//total_time += (head_service_time + arc_walking_time);
					    			
			    				}
			    				
			    				pw.println((stops.get(i-1)+1)+";"+(stops.get(i)+1)+";"+2+";"+worker); // Print a walking arc
			    				
			    				
			    			}

			    	}
					total_time += parking_time + service_time + moving_time + waiting_time;
				
				
			    // Print information of the route:
			    	
			    	System.out.println("\t"+worker+"\t"+total_time+"\t"+waiting_time+"\t"+service_time+"\t"+parking_time+"\t"+moving_time+"\t"+driving_distance+"\t"+walking_distance+"\t"+stops.toString()+"\t"+parking_sit.toString());	
			    	String inst_name = instance_identifier.replace(".txt", "");
			    	pw2.println(inst_name+";"+GlobalParameters.POLICY_NAME+";"+GlobalParameters.SEED+";"+GlobalParameters.NUMBER_WORKERS+";"+data.number_scheduled+";"+data.number_ondemand+";"+worker+";"+total_time+";"+waiting_time+";"+service_time+";"+parking_time+";"+moving_time+";"+driving_distance+";"+walking_distance+";"+seed+";"+dynamism_degree+";"+arrival_rate+";"+distribution+";"+series+";"+num_workers);
			    	
			}
			
		// Close the print writer:
			
			pw.close();	
			pw2.close();
	}
	
}
