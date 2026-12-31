package columnGeneration;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;

import dataStructures.DataHandler;
import dataStructures.GraphManager;
import parameters.GlobalParameters;
import parameters.GlobalParametersReader;

/**
 * Checks that every route of the policies is allowed by the rules of the bound, on the 45 instances with 30 requests 
 * and dynamism of 0.75 or more (INSTANCES=high, the default), on the other 45 with 30 requests (INSTANCES=low), or on the 180
 * with 50 and 100 requests and dynamism of 0.10 or more (INSTANCES=larger). The policies can return to the depot during the day: here they drive directly to the next request.
 * Usage: PolicyRoutesTest configuration results_folder [INSTANCES=group] [OPTION=value ...]
 */
public class PolicyRoutesTest {

	public static void main(String[] args) throws Exception {
		GlobalParametersReader.initialize(args[0]);
		GlobalParameters.MAX_WD_B2P = 2.5;
		String group = "high";
		for(int i = 2; i < args.length; i++) {
			String[] option = args[i].split("=");
			if(option[0].equals("INSTANCES")) {
				group = option[1];
				continue;
			}
			GlobalParameters.class.getField(option[0]).setBoolean(null, Boolean.parseBoolean(option[1]));
		}
		int instances = 0, routes = 0, with_walks = 0;
		Map<String, Integer> broken = new TreeMap<String, Integer>();
		String example = null;
		BufferedReader list = new BufferedReader(new FileReader("experiments/"+(group.equals("larger") ? "AllExperiments.txt" : "Experiments30.txt")));
		for(String line = list.readLine(); line != null; line = list.readLine()) {
			String name = line.split(";")[1];
			double dynamism = Double.parseDouble(name.split("_")[2]);
			boolean selected = group.equals("high") ? dynamism >= 0.75 : group.equals("low") ? dynamism < 0.75
					: dynamism >= 0.1 && !name.split("_")[5].equals("150");
			if(!selected) {
				continue;
			}
			instances++;
			new DataHandler(name);
			for(File policy : new File(args[1]).listFiles()) {
				if(!policy.getName().matches("[MP]-.*")) {
					continue;
				}
				File file = new File(policy, name.replace(".txt", "")+"/ActualRoutes.txt");
				Map<Integer, List<int[]>> workers = new TreeMap<Integer, List<int[]>>();
				for(String step : Files.readAllLines(file.toPath())) {
					String[] v = step.split(";");
					workers.computeIfAbsent(Integer.parseInt(v[3]), w -> new ArrayList<int[]>())
							.add(new int[] {Integer.parseInt(v[0]) - 1, Integer.parseInt(v[1]) - 1, Integer.parseInt(v[2])});
				}
				for(List<int[]> steps : workers.values()) {
					String route = direct(steps);
					if(route.isEmpty()) {
						continue;
					}
					routes++;
					with_walks += route.contains("_") ? 1 : 0;
					String rule = RouteRules.brokenRule(route);
					if(rule != null) {
						broken.merge(rule, 1, Integer::sum);
						example = policy.getName()+" "+name+" "+route;
					}
				}
			}
		}
		list.close();
		System.out.println("policy routes: "+routes+" on "+instances+" instances, "+with_walks+" with walks, not allowed: "+broken+(example == null ? "" : ", for example "+example));
		System.exit(broken.isEmpty() && instances == (group.equals("larger") ? 180 : 45) && routes > 0 ? 0 : 1);
	}

	/** Writes a route for the bound, without the visits to the depot during the day. */
	private static String direct(List<int[]> steps) {
		StringBuilder route = new StringBuilder();
		int from = 0;
		for(int[] step : steps) {
			if(step[2] == 1) {
				if(step[1] != 0 && step[1] != from) {
					route.append("("+from+"-"+step[1]+");");
					from = step[1];
				}
			}else {
				route.append("("+step[0]+"_"+step[1]+");");
				from = step[1];
			}
		}
		return route.length() == 0 ? "" : route+"("+from+"-"+GraphManager.end_depot.id+")";
	}
}
