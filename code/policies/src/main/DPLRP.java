package main;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;

import director.Solver;
import parameters.GlobalParameters;
import parameters.GlobalParametersReader;

/**
 * This is the main class of this project. 
 * 
 * It allows for solving the Dynamic Park and Loop Routing Problem by using an re optimization approach.
 * 
 * This re optimization approach is based on using the multi space sampling heuristic to sample new routes 
 * and to assembly or to adapt the current routing plan.
 * 
 * 
 * @author nicolas.cabrera-malik
 *
 */
public class DPLRP {

	public static void main(String[] args) {
		
		// ----------------SELECT THE MAIN PARAMETERS-----------------------
		
				// Select the txt file, with the instance specifications: The txt files are located in the experiments folder.
				
					String fileName = "AllExperiments.txt"; 
					
				// Select the instance you want to run, (i.e., the line of the txt file): 1-270
				
					int current_instance = 10;
					
				// Configuration file name:
					
					String config_file = "Cabrera/M-MI-G.xml";
					
					
			// ------------------------------------------------------------------	
				
			// Main logic:
				
				
				// Create a buffered reader:
				
				try {
					BufferedReader reader = new BufferedReader(new FileReader("./experiments/"+fileName));
					int count = 0;
					String line = reader.readLine();
					count++;
					while(line != null && count < current_instance) {
						line = reader.readLine();
						count++;
					}
					
					args = line.split(";");
					reader.close();
					
				} catch (IOException e1) {
					System.out.println("The file does not exists");
					System.exit(0);
				}
				
			// Store the instance name file:
				
			String instance_identifier = args[1];
			int number_workers = Integer.parseInt(args[2]);
			
			// Runs the code:
			
				try {
					
					// Loads the global parameters: some paths, the precision..
					
						GlobalParametersReader.initialize("./config/"+config_file);
						GlobalParameters.NUMBER_WORKERS = number_workers;
						
					// Check if the folder of the policy exists (For printing the results). If not, it creates it.
						
						String directoryName = GlobalParameters.RESULT_FOLDER;
						File directory = new File(directoryName);
					    if (! directory.exists()){
					        directory.mkdir();
					    }	
						
					// Creates a Solver:
						
						new Solver(instance_identifier);
						
					// Closes the code:
						
						System.exit(0);
					
				}catch(Exception e) {
					
					System.out.println("A problem running the code");
					e.printStackTrace();
				} 
		
		}	
	
}
